# K2 PRTouch protocol and upstream probe API regression tests.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import configparser
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from configfile import ConfigWrapper
from gcode import Coord, GCodeCommand
from pins import PrinterPins
from extras import prtouch, homing, z_tilt, z_thermal_adjust, gcode_move
from extras import temperature_combined, extended_zone_transform
from extras.bed_mesh import BedMesh, MoveSplitter
from kinematics.corexy import CoreXYKinematics
from test_managed_homing import EventPrinter


class PRTouchTests(unittest.TestCase):
    TOUCH_CLEAN = [
        'BOX_GO_TO_WASTEBIN', 'M109 S140', 'NOZZLE_CLEAN RETURN=0', 'M104 S0']

    def setUp(self):
        self.build()

    def build(self, primary=False, **probe_options):
        self.printer = printer = EventPrinter()
        printer.objects["pause_resume"].is_paused = False
        printer.config_error = RuntimeError
        parser = configparser.RawConfigParser()
        parser.read_dict({
            'prtouch': {'register_as_probe': str(primary), **probe_options},
            'printer': {'kinematics': 'corexy'},
            'stepper_z': {'position_min': '-2.', 'position_max': '350.'}})
        self.config = ConfigWrapper(printer, parser, {}, 'prtouch')
        ppins = printer.objects['pins'] = PrinterPins()
        self.main = printer.objects['mcu'] = mock.Mock()
        self.nozzle = printer.objects['mcu nozzle_mcu'] = mock.Mock()
        ppins.register_chip('mcu', self.main)
        ppins.register_chip('nozzle_mcu', self.nozzle)
        self.main.create_oid.return_value = 7
        self.nozzle.create_oid.return_value = 8
        for i, stepper in enumerate(printer.steppers.values(), 1):
            stepper.get_oid.return_value = i
            stepper.get_mcu.return_value = self.main
        self.main.get_constant_float.return_value = 1000000.
        self.nozzle.get_constant_float.return_value = 1000000.
        printer.objects["toolhead"].get_position.return_value = [1., 2., 3., 0.]
        self.heater = printer.objects['heaters'] = mock.Mock()
        self.heater.lookup_heater.return_value.get_temp.return_value = (
            25., 0.)
        self.box = printer.objects['box'] = mock.Mock()
        self.box.hotend_filament.return_value = None
        self.box.get_filament_sensor_state.return_value = (None, None)
        self.box.travel_velocity = 1800.
        self.wrapper = prtouch.load_config(self.config)
        # Route precision contact through the real CoreXY/native rail
        # homing implementation; only the physical rail is simulated.
        kin = printer.objects['toolhead'].get_kinematics()
        zrail = kin.rails[2]
        zrail.get_range.return_value = (-2., 350.)
        zrail.get_homing_info.return_value = SimpleNamespace(
            position_endstop=self.wrapper.position_endstop,
            positive_dir=False, speed=5., retract_dist=0.)
        zrail.get_endstops.return_value = [(self.wrapper, 'probe')]
        kin.home.side_effect = lambda hs: CoreXYKinematics.home(kin, hs)

    def test_upstream_ack_subscriptions_and_configuration(self):
        wrapper = self.wrapper
        wrapper._build_step_config()
        wrapper._build_pres_config()
        for mcu, oid in ((self.main, 7), (self.nozzle, 8)):
            args = mcu.register_serial_response.call_args.args
            self.assertEqual(args[1:], (
                'ack_prtouch oid=%c err=%c expar0=%u expar1=%u', oid))
        self.assertEqual(wrapper._step_acq_tick, 781)
        self.assertEqual(wrapper._pres_acq_tick, 781)
        self.assertIn('prtouch', self.printer.objects['pins'].chips)
        self.assertNotIn('probe', self.printer.objects['pins'].chips)

    def test_precise_home_has_one_public_command(self):
        names = [call.args[0] for call in
                 self.printer.gcode.register_command.call_args_list]
        self.assertIn('HOME_Z_PRECISE', names)
        self.assertIn('PREPARE_Z', names)
        self.assertNotIn('PRTOUCH_HOME', names)
        self.assertNotIn('PRTOUCH_HOME_Z', names)

    def test_legacy_print_temp_rejected_before_homing_or_cleaning(self):
        command = GCodeCommand(
            self.printer.gcode, 'HOME_Z_PRECISE',
            'HOME_Z_PRECISE PRINT_TEMP=200', {'PRINT_TEMP': '200'}, False)
        toolhead = self.printer.objects['toolhead']
        with self.assertRaisesRegex(command.error,
                                    'no longer accepts PRINT_TEMP'):
            self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.printer.gcode.run_script_from_command.assert_not_called()
        toolhead.manual_move.assert_not_called()
        toolhead.set_position.assert_not_called()

    def test_precise_home_keeps_configured_contact_coordinate(self):
        self.build(z_offset='1.25')
        wrapper = self.wrapper
        wrapper._check_operation = mock.Mock()
        wrapper._multi_sample_probe_z = mock.Mock(
            return_value=(.3, [.29, .3, .31], [.29, .3, .31]))
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        toolhead.get_position.side_effect = lambda: [120., 130., 5., 0.]
        command = GCodeCommand(
            self.printer.gcode, 'HOME_Z_PRECISE', 'HOME_Z_PRECISE', {}, False)
        wrapper._cmd_HOME_Z_PRECISE(command)
        rewritten = toolhead.set_position.call_args.args[0]
        self.assertAlmostEqual(rewritten[2], 5.95)
        wrapper._multi_sample_probe_z.assert_called_once_with(
            command, expected_z=1.25)

    def _native_thermal_fixture(self, primary=True, mesh=False,
                                model='k2-plus', cutoff=None):
        model_cfg = configparser.RawConfigParser(strict=False)
        model_cfg.read(Path(__file__).resolve().parents[2] /
                       'config' / 'k2' / (model + '.cfg'))
        self.build(primary=primary, z_offset='1.25',
                   home_xy=model_cfg['prtouch']['home_xy'])
        home_xy = [float(v) for v in
                   model_cfg['prtouch']['home_xy'].split(',')]
        printer = self.printer
        toolhead = printer.objects['toolhead']
        position = [*home_xy, 5., 0.]
        kin = toolhead.get_kinematics()
        kin.rails[2].get_range.return_value = (
            model_cfg.getfloat('stepper_z', 'position_min'),
            model_cfg.getfloat('stepper_z', 'position_max'))
        if not primary:
            # Secondary PRTouch can establish direct contact even if the
            # Z rail has a conventional endstop instead of a virtual probe.
            kin.rails[2].get_endstops.return_value = [
                (object(), 'stepper_z')]
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        toolhead.get_position.side_effect = lambda: list(position)

        def set_position(pos, homing_axes=""):
            position[:] = pos
            printer.send_event('toolhead:set_position')

        def manual_move(pos, speed):
            for i, value in enumerate(pos):
                if value is not None:
                    position[i] = value
            printer.send_event('toolhead:manual_move')

        def move(pos, speed):
            position[:] = pos

        toolhead.set_position.side_effect = set_position
        toolhead.manual_move.side_effect = manual_move
        toolhead.move.side_effect = move
        printer.gcode.Coord = Coord
        gmove = printer.objects['gcode_move'] = gcode_move.GCodeMove(
            self.config)
        bed = BedMesh.__new__(BedMesh)
        bed.toolhead = toolhead
        bed.last_position = list(position)
        bed.fade_start, bed.fade_end, bed.fade_dist = 5., 50., 45.
        bed.fade_target = bed.tool_offset = 0.
        bed.log_fade_complete = False
        bed.z_mesh = (SimpleNamespace(calc_z=lambda x, y: .03)
                      if mesh else None)
        config = SimpleNamespace(getfloat=lambda name, default, **kw: default)
        bed.splitter = MoveSplitter(config, printer.gcode)
        bed.splitter.initialize(bed.z_mesh, bed.fade_target)
        gmove.set_move_transform(bed)

        parser = configparser.RawConfigParser()
        parser.read_dict({'z_thermal_adjust': {
            'temp_coeff': '-.001', 'min_temp': '-30', 'max_temp': '350',
            'max_z_adjustment': '.2', 'smooth_time': '2'}})
        thermal = printer.objects['z_thermal_adjust'] = (
            z_thermal_adjust.ZThermalAdjuster(ConfigWrapper(
                printer, parser, {}, 'z_thermal_adjust')))
        printer.steppers['z'].get_step_dist.return_value = .001
        thermal.handle_connect()
        # Use the same virtual single-source sensor as the model profiles.
        printer.objects['extruder'] = mock.Mock()
        printer.objects['extruder'].get_status.return_value = {
            'temperature': 140.}
        self.main.estimated_print_time.side_effect = lambda t: t
        parser.read_dict({'temperature_combined': {
            'sensor_list': 'extruder', 'combination_method': 'mean',
            'maximum_deviation': '1.0'}})
        sensor = temperature_combined.PrinterSensorCombined(ConfigWrapper(
            printer, parser, {}, 'temperature_combined'))
        sensor.setup_minmax(-30., 350.)
        sensor.setup_callback(thermal.temperature_callback)
        sensor._handle_connect()
        sensor._temperature_update_event(100.)
        self.thermal_sensor = sensor
        thermal.ref_temperature = 40.
        gmove._handle_ready()
        # The K2 service-zone transform wraps the thermal and mesh
        # transforms at klippy:ready, just as in the real model profiles.
        printer.gcode.ready_gcode_handlers = {}
        printer.gcode.gcode_handlers = {}
        toolhead.Coord = Coord
        toolhead.kin = SimpleNamespace(
            rails=[SimpleNamespace(position_min=0., position_max=350.),
                   SimpleNamespace(position_min=0., position_max=352.)],
            axes_min=(0., 0., 0.), axes_max=(350., 352., 350.),
            limits=[(0., 350.), (0., 352.), (0., 350.)],
            get_status=lambda t: {'homed_axes': 'xyz'})
        parser.read_dict({'extended_zone_transform': {},
                          'printer': {'kinematics': 'corexy'}})
        zone = extended_zone_transform.ExtendedZoneTransform(
            ConfigWrapper(printer, parser, {}, 'extended_zone_transform'))
        zone._handle_ready()
        self.assertIs(zone.next_transform, thermal)
        self.assertIs(thermal.next_transform, bed)
        # A previously applied native correction, not a G-code offset.
        self.assertAlmostEqual(thermal.z_adjust_mm, .1)
        if cutoff is not None:
            # This correction was already applied below the cutoff during
            # the previous print and then retained at clearance.
            thermal.off_above_z = cutoff

        def sample(gcmd, expected_z):
            toolhead.set_position([position[0], position[1], .3,
                                   position[3]])
            return .3, [.29, .3, .31], [.29, .3, .31]

        self.wrapper._multi_sample_probe_z = mock.Mock(side_effect=sample)
        return thermal, gmove, position

    def test_native_thermal_reference_with_existing_precise_home_moves(self):
        for model, primary, current_xy, mesh, cutoff in (
                ('k2-plus', True, False, False, None),
                ('k2-pro', True, True, True, None),
                ('k2-plus', False, True, False, None),
                ('k2-pro', True, False, True, 1.),
                ('k2-plus', True, False, False, 1.)):
            with self.subTest(model=model, primary=primary,
                              current_xy=current_xy, mesh=mesh,
                              cutoff=cutoff):
                thermal, gmove, position = self._native_thermal_fixture(
                    primary=primary, mesh=mesh, model=model, cutoff=cutoff)
                command = GCodeCommand(
                    self.printer.gcode, 'HOME_Z_PRECISE', '',
                    {'CURRENT_XY': str(int(current_xy)), 'CLEAN': '0'},
                    False)
                phoming = homing.PrinterHoming(self.config)
                self.printer.objects['homing'] = phoming
                phoming.begin_homing_session('Z')
                # Preserve live offsets and X/Y/E coordinates. Native
                # homing discards only a transient G92 Z coordinate.
                gmove.homing_position = [.01, .02, .04, 0.]
                gmove.base_position = [.1, .2, .7, .8]
                completed = []
                self.printer.register_event_handler(
                    'homing:home_axes', lambda state: completed.append(
                        (state, list(state.get_axes()))))
                self.wrapper.cmd_HOME_Z_PRECISE(command)
                self.printer.gcode.run_script_from_command.assert_not_called()
                self.assertEqual(len(completed), 1)
                self.assertIsInstance(completed[0][0], homing.Homing)
                self.assertEqual(completed[0][1], [2])
                self.assertEqual(thermal.ref_temperature, 140.)
                self.assertFalse(thermal.ref_temp_override)
                self.assertEqual(thermal.z_adjust_mm, 0.)
                self.assertEqual(thermal.last_z_adjust_mm, 0.)
                self.assertAlmostEqual(gmove.last_position[2],
                                       position[2] - (.03 if mesh else 0.))
                self.assertEqual(gmove.homing_position,
                                 [.01, .02, .04, 0.])
                self.assertEqual(gmove.base_position, [.1, .2, .04, .8])
                contact = self.printer.objects['toolhead'].set_position
                self.assertAlmostEqual(contact.call_args.args[0][2],
                                       0. if current_xy else 1.25)

                # First pure Z at the contact temperature after clearing
                # the old adjustment must not retain that old correction.
                gmove.cmd_G1(GCodeCommand(
                    self.printer.gcode, 'G1', '', {'Z': '.25'}, False))
                self.assertAlmostEqual(
                    position[2], .29 + (.03 if mesh else 0.))
                # Native Klipper updates on XY motion and retains the
                # applied adjustment for subsequent Z-only/E-only moves.
                self.printer.reactor.now = 102.
                self.printer.objects['extruder'].get_status.return_value = {
                    'temperature': 240.}
                self.thermal_sensor._temperature_update_event(102.)
                for params in ({'Z': '.65'}, {'X': '125', 'Y': '135'},
                               {'Z': '.25'}, {'E': '1'}):
                    gmove.cmd_G1(GCodeCommand(
                        self.printer.gcode, 'G1', '', params, False))
                    if 'X' in params:
                        self.assertAlmostEqual(thermal.z_adjust_mm, .1)
                    elif params.get('Z') == '.65':
                        self.assertEqual(thermal.z_adjust_mm, 0.)
                    elif params.get('Z') == '.25' or 'E' in params:
                        self.assertAlmostEqual(
                            position[2], .39 + (.03 if mesh else 0.))
                # Pause/resume saves logical coordinates, not the
                # temperature-corrected physical nozzle position.
                gmove.cmd_SAVE_GCODE_STATE(GCodeCommand(
                    self.printer.gcode, 'SAVE_GCODE_STATE', '',
                    {'NAME': 'PAUSE_STATE'}, False))
                gmove.cmd_G1(GCodeCommand(
                    self.printer.gcode, 'G1', '',
                    {'X': '140', 'Y': '150', 'Z': '7'}, False))
                self.printer.reactor.now = 104.
                self.printer.objects['extruder'].get_status.return_value = {
                    'temperature': 220.}
                self.thermal_sensor._temperature_update_event(104.)
                gmove.cmd_RESTORE_GCODE_STATE(GCodeCommand(
                    self.printer.gcode, 'RESTORE_GCODE_STATE', '',
                    {'NAME': 'PAUSE_STATE', 'MOVE': '1'}, False))
                self.assertEqual(thermal.ref_temperature, 140.)
                self.assertAlmostEqual(thermal.z_adjust_mm, .08)
                self.assertAlmostEqual(
                    position[2], .37 + (.03 if mesh else 0.))
                phoming.end_homing_session()

    def test_standard_g28_and_precise_home_clear_native_cutoff_cache(self):
        for model in ('k2-plus', 'k2-pro'):
            with self.subTest(model=model):
                thermal, gmove, position = self._native_thermal_fixture(
                    model=model, cutoff=1.)
                printer = self.printer
                toolhead = printer.objects['toolhead']
                session = mock.Mock()

                def probe(gcmd):
                    toolhead.set_position([position[0], position[1], .3,
                                           position[3]])

                session.run_probe.side_effect = probe
                session.pull_probed_results.return_value = [
                    SimpleNamespace(bed_z=.3 - 1.25)]
                printer.objects['probe'].start_probe_session = mock.Mock(
                    return_value=session)
                printer.gcode.create_gcode_command.side_effect = (
                    lambda name, line, params: GCodeCommand(
                        printer.gcode, name, line, params, False))
                phoming = homing.PrinterHoming(self.config)
                printer.objects['homing'] = phoming
                phoming.cmd_G28(GCodeCommand(
                    printer.gcode, 'G28', 'G28 Z', {'Z': ''}, False))
                self.assertEqual(thermal.ref_temperature, 140.)
                self.assertEqual(thermal.z_adjust_mm, 0.)
                # Existing post-home clearance/reset synchronizes the
                # native remaining cache, exactly as precise home does.
                toolhead.manual_move([None, None, 5.], 5.)
                gmove.reset_last_position()
                self.assertEqual(thermal.last_z_adjust_mm, 0.)
                self.assertAlmostEqual(gmove.last_position[2], 5.)

    def test_precise_native_home_releases_temporary_z_before_accepting(self):
        for succeeds in (True, False):
            with self.subTest(succeeds=succeeds):
                self.build(primary=True)
                wrapper = self.wrapper
                toolhead = self.printer.objects['toolhead']
                toolhead.get_status.return_value = {'homed_axes': 'xy'}
                toolhead.get_position.side_effect = lambda: [120., 130.,
                                                               5., 0.]
                wrapper._seed_z_homed_if_needed = mock.Mock()
                wrapper._check_operation = mock.Mock()
                events = []
                kin = toolhead.get_kinematics()
                kin.clear_homing_state.side_effect = (
                    lambda axes: events.append(('clear', axes)))
                toolhead.set_position.side_effect = (
                    lambda pos, homing_axes: events.append(
                        ('set', homing_axes)))
                self.printer.register_event_handler(
                    'homing:home_axes', lambda state: events.append(
                        ('complete', state.get_axes())))
                if succeeds:
                    wrapper._multi_sample_probe_z = mock.Mock(
                        return_value=(.3, [.29, .3, .31],
                                      [.29, .3, .31]))
                else:
                    wrapper._multi_sample_probe_z = mock.Mock(
                        side_effect=RuntimeError('no accepted contact'))
                command = GCodeCommand(
                    self.printer.gcode, 'HOME_Z_PRECISE', '', {}, False)
                if succeeds:
                    wrapper._cmd_HOME_Z_PRECISE(command)
                    self.assertEqual(events, [('clear', 'z'), ('set', 'z'),
                                              ('complete', [2])])
                else:
                    with self.assertRaisesRegex(RuntimeError,
                                                'no accepted contact'):
                        wrapper._cmd_HOME_Z_PRECISE(command)
                    self.assertEqual(events, [('clear', 'z')])

    def test_native_thermal_reference_unchanged_when_contact_fails(self):
        thermal, _, _ = self._native_thermal_fixture()
        self.wrapper._multi_sample_probe_z.side_effect = RuntimeError(
            'contact failed')
        command = GCodeCommand(self.printer.gcode, 'HOME_Z_PRECISE', '',
                               {'CLEAN': '0'}, False)
        with self.assertRaisesRegex(RuntimeError, 'contact failed'):
            self.wrapper._cmd_HOME_Z_PRECISE(command)
        self.assertEqual(thermal.ref_temperature, 40.)
        self.printer.gcode.run_script_from_command.assert_not_called()

    def test_native_thermal_reference_unchanged_when_cancelled(self):
        thermal, _, _ = self._native_thermal_fixture()
        phoming = homing.PrinterHoming(self.config)
        self.printer.objects['homing'] = phoming
        phoming.begin_homing_session('Z')

        def sample(gcmd, expected_z):
            phoming.request_homing_abort('cancelled after sampling')
            return .3, [.29, .3, .31], [.29, .3, .31]

        self.wrapper._multi_sample_probe_z.side_effect = sample
        completed = []
        self.printer.register_event_handler(
            'homing:home_axes', lambda state: completed.append(state))
        command = GCodeCommand(self.printer.gcode, 'HOME_Z_PRECISE', '',
                               {'CLEAN': '0'}, False)
        with self.assertRaisesRegex(RuntimeError, 'cancelled after sampling'):
            self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.assertEqual(thermal.ref_temperature, 40.)
        self.printer.gcode.run_script_from_command.assert_not_called()
        self.printer.objects['toolhead'].set_position.assert_not_called()
        self.assertEqual(completed, [])

    def test_native_thermal_reference_unchanged_when_paused(self):
        thermal, _, _ = self._native_thermal_fixture()
        self.printer.objects['pause_resume'].is_paused = True
        command = GCodeCommand(self.printer.gcode, 'HOME_Z_PRECISE', '',
                               {'CLEAN': '0'}, False)
        with self.assertRaisesRegex(command.error, 'Cannot home Z'):
            self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.assertEqual(thermal.ref_temperature, 40.)
        self.printer.gcode.run_script_from_command.assert_not_called()

    def test_primary_probe_uses_upstream_session_interface(self):
        self.build(primary=True)
        wrapper = self.wrapper
        pprobe = self.printer.objects['probe']
        self.assertIs(pprobe.mcu_probe, wrapper)
        self.assertIs(wrapper._printer_probe, pprobe)
        self.assertIs(self.printer.objects['pins'].chips['probe'], wrapper)
        self.assertTrue(callable(pprobe.start_probe_session))
        self.assertTrue(callable(pprobe.start_endstop_monitoring))

    def test_ack_error_and_timeout_prevent_arming(self):
        wrapper = self.wrapper
        wrapper._ack_by_source_oid[('step', 7)] = {
            'oid': 7, 'err': 1, 'expar0': 0, 'expar1': 0}
        with self.assertRaisesRegex(RuntimeError, 'failed'):
            wrapper._await_ack_ok('step', 7, 'start', 0)
        with self.assertRaisesRegex(RuntimeError, 'timeout'):
            wrapper._await_ack_ok('step', 7, 'start', 0)
        self.assertFalse(wrapper._armed)

    def test_home_start_requires_verified_arm(self):
        with self.assertRaisesRegex(RuntimeError, 'not armed'):
            self.wrapper.home_start(1., .001, 4, .01)
        self.main.setup_pin.return_value.home_start.assert_not_called()

    def test_probe_arm_settles_after_both_acknowledgments(self):
        wrapper = self.wrapper
        wrapper._disarm = mock.Mock()
        events = []
        wrapper._run_checked = mock.Mock(
            side_effect=lambda source, *args: events.append(source))
        wrapper._query_swap_triggered = mock.Mock(
            side_effect=lambda: events.append('query') or False)
        wrapper._check_operation = mock.Mock()
        original_pause = wrapper.reactor.pause
        delays = []

        def pause(deadline):
            events.append('pause')
            delays.append(deadline - wrapper.reactor.monotonic())
            return original_pause(deadline)

        wrapper.reactor.pause = pause
        wrapper._arm()
        self.assertTrue(wrapper._armed)
        self.assertEqual(events, ['pause', 'step', 'pres', 'pause', 'query'])
        self.assertAlmostEqual(delays[-1], 0.134375)

    def test_swap_query_uses_current_mcu_time(self):
        wrapper = self.wrapper
        wrapper.mcu_endstop.query_endstop.return_value = 0
        wrapper._query_swap_triggered()
        wrapper.step_mcu.estimated_print_time.assert_called_once_with(
            wrapper.reactor.monotonic())
        wrapper.mcu_endstop.query_endstop.assert_called_once_with(
            wrapper.step_mcu.estimated_print_time.return_value)

    def test_zero_step_probe_trigger_logs_pressure_diagnostic(self):
        wrapper = self.wrapper
        wrapper._armed = True
        wrapper._probing_move_active = True
        wrapper._last_home_wait_result = 1.0
        wrapper._report_probe_diagnostic = mock.Mock()
        wrapper._disarm = mock.Mock()
        hmove = mock.Mock(
            triggered_endstops=('probe',), force_stop_requested=False,
            stepper_positions=[mock.Mock(start_pos=12, trig_pos=12)])

        wrapper.probe_finish(hmove)

        wrapper._report_probe_diagnostic.assert_called_once_with(
            log_only=True)
        wrapper._disarm.assert_called_once_with(verify_release=True)

    def test_monitor_trigger_records_pressure_before_disarm(self):
        wrapper = self.wrapper
        for check, signal, expected in ((False, ('stepper_z',), True),
                                        (False, (), False),
                                        (True, ('stepper_z',), False)):
            with self.subTest(check=check, signal=signal):
                wrapper._armed = True
                wrapper._probing_move_active = False
                wrapper._last_home_wait_result = 1.0 if signal else 0.0
                events = []
                wrapper._report_probe_diagnostic = mock.Mock(
                    side_effect=lambda **kw: events.append('diagnostic'))
                wrapper._disarm = mock.Mock(
                    side_effect=lambda **kw: events.append('disarm'))
                wrapper.probe_finish(mock.Mock(
                    check_triggered=check, triggered_endstops=signal,
                    force_stop_requested=False))
                self.assertEqual(events, ['diagnostic', 'disarm'] if expected
                                 else ['disarm'])
                wrapper._disarm.assert_called_once_with(verify_release=True)

    def test_monitor_diagnostic_failure_cannot_replace_safety_stop(self):
        wrapper = self.wrapper
        wrapper._armed = True
        wrapper._probing_move_active = False
        wrapper._report_probe_diagnostic = mock.Mock(
            side_effect=RuntimeError('pressure read failed'))
        wrapper._disarm = mock.Mock()
        with self.assertLogs(level='ERROR') as logged:
            wrapper.probe_finish(mock.Mock(check_triggered=False,
                                          triggered_endstops=('stepper_z',)))
        self.assertIn('rise safety diagnostic failed', logged.output[0])
        wrapper._disarm.assert_called_once_with(verify_release=True)

    def test_probe_session_slows_only_heatbreak_fan_and_restores(self):
        wrapper = self.wrapper
        self.assertEqual(wrapper.probe_heatbreak_fan_settle, 4.0)
        fan = self.printer.objects['heater_fan heatbreak_fan'] = mock.Mock(
            fan_speed=1.0, last_speed=1.0)
        motor = self.printer.objects['controller_fan extruder_motor_fan'] = (
            mock.Mock(fan_speed=1.0, last_speed=1.0))
        wrapper.reactor.pause = mock.Mock()

        wrapper._prepare_heatbreak_fan()
        wrapper._prepare_heatbreak_fan()
        self.assertEqual((fan.fan_speed, motor.fan_speed), (0.6, 1.0))
        fan.callback.assert_called_once()
        wrapper.reactor.pause.assert_called_once()
        motor.callback.assert_not_called()
        wrapper.multi_probe_end()
        self.assertEqual((fan.fan_speed, motor.fan_speed), (1.0, 1.0))
        self.assertEqual(fan.callback.call_count, 2)

    def test_precise_home_keeps_heatbreak_fan_slow_across_touches(self):
        wrapper = self.wrapper
        fan = self.printer.objects['heater_fan heatbreak_fan'] = mock.Mock(
            fan_speed=1.0, last_speed=1.0)
        wrapper.reactor.pause = mock.Mock()

        with wrapper._probe_fan_scope():
            wrapper._prepare_heatbreak_fan()
            wrapper.multi_probe_end()
            wrapper._prepare_heatbreak_fan()
            wrapper.multi_probe_end()
            self.assertEqual(fan.fan_speed, 0.6)
            wrapper.reactor.pause.assert_called_once()

        self.assertEqual(fan.fan_speed, 1.0)
        self.assertEqual(fan.callback.call_count, 2)

    def test_standalone_touch_restores_heatbreak_fan(self):
        wrapper = self.wrapper
        fan = self.printer.objects['heater_fan heatbreak_fan'] = mock.Mock(
            fan_speed=1.0, last_speed=1.0)
        wrapper.reactor.pause = mock.Mock()
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        toolhead.get_position.return_value = [175., 175., 5., 0.]
        gcmd = mock.Mock()
        gcmd.get_float.side_effect = lambda name, default, **kw: default

        def touch(pos, speed, command):
            wrapper._prepare_heatbreak_fan()
            return [175., 175., 0.02, 0.]

        wrapper.probing_move = mock.Mock(side_effect=touch)
        self.assertEqual(wrapper._probe_one(gcmd), [175., 175., 0.02])
        self.assertEqual(fan.fan_speed, 1.0)
        self.assertIsNone(wrapper._saved_heatbreak_fan)

    def test_probe_fan_scope_keeps_fan_slow_across_contacts(self):
        wrapper = self.wrapper
        fan = self.printer.objects['heater_fan heatbreak_fan'] = mock.Mock(
            fan_speed=1.0, last_speed=1.0)
        wrapper.reactor.pause = mock.Mock()

        with wrapper._probe_fan_scope():
            wrapper._prepare_heatbreak_fan()
            wrapper.multi_probe_end()
            wrapper._prepare_heatbreak_fan()
            self.assertEqual(fan.fan_speed, 0.6)

        wrapper.reactor.pause.assert_called_once()
        self.assertEqual(fan.fan_speed, 1.0)

    def test_probe_arm_failure_restores_heatbreak_fan(self):
        wrapper = self.wrapper
        fan = self.printer.objects['heater_fan heatbreak_fan'] = mock.Mock(
            fan_speed=1.0, last_speed=1.0)
        wrapper.reactor.pause = mock.Mock()
        wrapper._arm = mock.Mock(side_effect=RuntimeError('arm failed'))

        with self.assertRaisesRegex(RuntimeError, 'arm failed'):
            wrapper.probe_prepare(None)

        self.assertEqual(fan.fan_speed, 1.0)
        self.assertIsNone(wrapper._saved_heatbreak_fan)

    def test_probe_fan_restores_when_settle_fails(self):
        wrapper = self.wrapper
        fan = self.printer.objects['heater_fan heatbreak_fan'] = mock.Mock(
            fan_speed=1.0, last_speed=1.0)
        wrapper.reactor.pause = mock.Mock(
            side_effect=RuntimeError('settle stopped'))

        with self.assertRaisesRegex(RuntimeError, 'settle stopped'):
            wrapper._prepare_heatbreak_fan()

        self.assertEqual(fan.fan_speed, 1.0)
        self.assertEqual(fan.callback.call_count, 2)

    def test_arm_rejects_swap_still_asserted_after_settling(self):
        wrapper = self.wrapper
        wrapper._disarm = mock.Mock()
        wrapper._run_checked = mock.Mock()
        wrapper._check_operation = mock.Mock()
        wrapper._query_swap_triggered = mock.Mock(return_value=True)

        with self.assertRaisesRegex(RuntimeError, 'swap endstop asserted'):
            wrapper._arm()

        self.assertFalse(wrapper._armed)
        wrapper._disarm.assert_called_with(swallow=True)

    def test_shutdown_rejects_protocol_commands(self):
        self.printer.shutdown = 'stopped'
        command = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'after shutdown'):
            self.wrapper._run_checked('step', command, [7], 7, 'start', 0)
        command.send.assert_not_called()

    def test_delta_frame_decoder_rejects_truncation(self):
        self.assertEqual(prtouch._decode_prtouch_frame(
            bytes((3, 0, 10, 255, 2)), True), [10, 9, 11])
        for data in (bytes((4,)), bytes((2, 0, 10))):
            with self.assertRaises(ValueError):
                prtouch._decode_prtouch_frame(data, True)

    def test_both_controller_acks_are_required_before_arm(self):
        wrapper = self.wrapper
        wrapper._build_step_config()
        wrapper._build_pres_config()
        wrapper._disarm = mock.Mock()
        wrapper._query_swap_triggered = lambda: False
        wrapper.start_step_cmd = mock.Mock()
        wrapper.start_pres_cmd = mock.Mock()
        wrapper.start_step_cmd.send.side_effect = lambda values: (
            wrapper._handle_ack('step', {
                'oid': 7, 'err': 0, 'expar0': 0, 'expar1': 0}))
        wrapper.start_pres_cmd.send.side_effect = lambda values: (
            wrapper._handle_ack('pres', {
                'oid': 8, 'err': 1, 'expar0': 0x40, 'expar1': 0}))
        with self.assertRaisesRegex(RuntimeError, 'ack err=1'):
            wrapper._arm()
        self.assertFalse(wrapper._armed)
        wrapper._disarm.assert_called_with(swallow=True)
        wrapper.start_pres_cmd.send.side_effect = lambda values: (
            wrapper._handle_ack('pres', {
                'oid': 8, 'err': 0, 'expar0': 0x40, 'expar1': 0}))
        wrapper._arm()
        self.assertTrue(wrapper._armed)

    def test_upstream_probe_session_returns_probe_results(self):
        wrapper = self.wrapper
        pprobe = prtouch._PRTouchPrinterProbe(self.config, wrapper)
        wrapper._printer_probe = pprobe
        wrapper.probing_move = mock.Mock(return_value=[1., 2., .5, 0.])
        wrapper.multi_probe_end = mock.Mock()
        gcmd = mock.Mock()
        gcmd.get_float.side_effect = lambda name, default, **kw: default
        session = prtouch._PRTouchHardwareSession(
            wrapper, pprobe.probe_offsets, pprobe.param_helper)
        session.run_probe(gcmd)
        result = session.pull_probed_results()[0]
        self.assertEqual((result.test_x, result.test_y, result.test_z),
                         (1., 2., .5))
        self.assertEqual(result.bed_z, .5)
        session.end_probe_session()
        wrapper.multi_probe_end.assert_called_once()
        gcmd.get_int.side_effect = lambda name, default, **kw: default
        gcmd.get.side_effect = lambda name, default=None: default
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xyz'}
        averaged = pprobe.start_probe_session(gcmd)
        try:
            averaged.run_probe(gcmd)
            self.assertEqual(averaged.pull_probed_results()[0].test_z, .5)
        finally:
            averaged.end_probe_session()
        with pprobe.start_endstop_monitoring(gcmd) as endstop:
            self.assertIs(endstop, wrapper)

    def test_unknown_z_cannot_be_seeded_with_an_assumed_height(self):
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xy'}
        with self.assertRaisesRegex(RuntimeError, 'requires known Z'):
            self.wrapper._seed_z_homed_if_needed(toolhead)
        toolhead.set_position.assert_not_called()

    def test_abort_after_sampling_prevents_z_frame_rewrite(self):
        wrapper = self.wrapper
        phoming = homing.PrinterHoming(self.config)
        self.printer.objects['homing'] = phoming
        phoming.begin_homing_session('Z')
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        gcmd = mock.Mock()
        gcmd.get_command_parameters.return_value = {}
        gcmd.get_int.side_effect = lambda key, default=0, **kw: default
        gcmd.get_float.side_effect = lambda key, default=None, **kw: default

        def sample(command, expected_z=None):
            phoming.request_homing_abort('sample stop')
            return 0., [0.], [0.]

        wrapper._multi_sample_probe_z = sample
        with self.assertRaisesRegex(RuntimeError, 'sample stop'):
            wrapper.cmd_HOME_Z_PRECISE(gcmd)
        toolhead.set_position.assert_not_called()

    def test_home_selects_center_or_current_xy_with_one_command(self):
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xyz'}
        command.get_int.side_effect = (
            lambda key, default=0, **kw: 0 if key == 'CLEAN' else default)
        self.wrapper._managed_home = mock.Mock()
        self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.wrapper._managed_home.assert_called_once_with(
            command, current_xy=False)

        self.wrapper._managed_home.reset_mock()
        command.get_int.side_effect = (
            lambda key, default=0, **kw: 0 if key == 'CLEAN' else 1)
        self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.wrapper._managed_home.assert_called_once_with(
            command, current_xy=True)

    def test_precise_home_cleans_after_non_k2_initial_home(self):
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xy'}
        self.printer.objects['toolhead'].get_position.return_value = [
            1., 2., 0., 0.]
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.get_float.side_effect = lambda key, default=None, **kw: default
        command.get_int.side_effect = lambda key, default=0, **kw: default
        self.wrapper._managed_home = mock.Mock()
        self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.assertEqual(
            [call.args[0] for call in
             self.printer.gcode.run_script_from_command.call_args_list],
            ['G28 Z'] + self.TOUCH_CLEAN)
        self.printer.objects['toolhead'].manual_move.assert_called_once_with(
            [None, None, 5.], self.wrapper.lift_speed)

    def test_precise_home_cleans_after_k2_initial_home_wipe(self):
        self.printer.objects['k2_homing_sequence'] = mock.Mock(
            probe_max_temperature=150., clearance=5., travel_clearance=30.,
            xy_service_speed=120.)
        self.printer.objects["z_align"] = mock.Mock(fast_drop_speed=15.)
        self.printer.objects["toolhead"].get_kinematics().max_z_velocity = 10.
        heaters = self.printer.objects['heaters'] = mock.Mock()
        heaters.lookup_heater.return_value.get_temp.return_value = (25., 0.)
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xy'}
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.get_float.side_effect = lambda key, default=None, **kw: default
        command.get_int.side_effect = lambda key, default=0, **kw: default
        self.wrapper._managed_home = mock.Mock()
        self.wrapper.cmd_HOME_Z_PRECISE(command)
        commands = [call.args[0] for call in
                    self.printer.gcode.run_script_from_command.call_args_list]
        self.assertEqual(commands, ['G28 Z'] + self.TOUCH_CLEAN)
        self.printer.objects['toolhead'].manual_move.assert_called_once_with(
            [None, None, 30.], 10.)

    def test_precise_home_lifts_before_wiping_known_z(self):
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        toolhead.get_position.return_value = [14., 25., 0., 0.]
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.get_float.side_effect = lambda key, default=None, **kw: default
        command.get_int.side_effect = lambda key, default=0, **kw: default
        self.wrapper._managed_home = mock.Mock()

        self.wrapper.cmd_HOME_Z_PRECISE(command)

        toolhead.manual_move.assert_called_once_with(
            [None, None, 5.], self.wrapper.lift_speed)
        self.assertEqual(toolhead.wait_moves.call_count, 4)
        commands = [call.args[0] for call in
                    self.printer.gcode.run_script_from_command.call_args_list]
        self.assertEqual(commands, self.TOUCH_CLEAN)

    def test_current_xy_wipe_lifts_without_changing_xy(self):
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        toolhead.get_position.return_value = [14., 25., 0., 0.]
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.get_float.side_effect = lambda key, default=None, **kw: default
        command.get_int.side_effect = (
            lambda key, default=0, **kw: 1 if key == 'CURRENT_XY'
            else default)
        self.wrapper._managed_home = mock.Mock()

        self.wrapper.cmd_HOME_Z_PRECISE(command)

        toolhead.manual_move.assert_called_once_with(
            [None, None, 5.], self.wrapper.lift_speed)
        self.wrapper._managed_home.assert_called_once_with(
            command, current_xy=True)
        self.box.service_zone.manual_move.assert_called_once_with(
            [14., 25., None, None], 30.)

    def test_precise_home_cleans_when_z_is_already_known(self):
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xyz'}
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.get_float.side_effect = lambda key, default=None, **kw: default
        command.get_int.side_effect = lambda key, default=0, **kw: default
        self.wrapper._managed_home = mock.Mock()
        self.wrapper.cmd_HOME_Z_PRECISE(command)
        commands = [call.args[0] for call in
                    self.printer.gcode.run_script_from_command.call_args_list]
        self.assertEqual(commands, self.TOUCH_CLEAN)

    def test_precise_clean_uses_touch_temperature_with_filament_history(self):
        self.box.get_filament_sensor_state.return_value = (False, None)
        self.box.hotend_filament.return_value = {
            'temperature': 245, 'material': 'PETG'}
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xyz'}
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.get_int.side_effect = lambda key, default=0, **kw: default
        command.get_float.side_effect = lambda key, default=None, **kw: default
        self.wrapper._managed_home = mock.Mock()

        self.wrapper.cmd_HOME_Z_PRECISE(command)

        self.box.hotend_filament.assert_not_called()
        commands = [call.args[0] for call in
                    self.printer.gcode.run_script_from_command.call_args_list]
        self.assertEqual(commands, [
            'BOX_GO_TO_WASTEBIN', 'M109 S140', 'NOZZLE_CLEAN RETURN=0',
            'M104 S0'])

    def test_hot_clean_override_cools_to_touch_temperature(self):
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xyz'}
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.get_int.side_effect = lambda key, default=0, **kw: default
        command.get_float.side_effect = (
            lambda key, default=None, **kw: 175.
            if key == 'CLEAN_TEMP' else default)
        self.wrapper._managed_home = mock.Mock()

        self.wrapper.cmd_HOME_Z_PRECISE(command)

        commands = [call.args[0] for call in
                    self.printer.gcode.run_script_from_command.call_args_list]
        self.assertEqual(commands, [
            'BOX_GO_TO_WASTEBIN', 'M109 S175', 'NOZZLE_CLEAN RETURN=0',
            'M109 S140', 'NOZZLE_CLEAN RETURN=0 SCRUB=0', 'M104 S0'])

    def test_cooldown_and_bed_wait_share_one_final_wipe(self):
        for delay in (0., 1.):
            with self.subTest(delay=delay):
                self.build()
                reactor = self.wrapper.reactor
                run = self.printer.gcode.run_script_from_command

                def finish():
                    run('TEST_FINISH_WARMUP')
                    reactor.pause(reactor.monotonic() + delay)

                with self.wrapper._nozzle_ready_for_touch(
                        mock.Mock(), clean_temp=175., wait_at_wastebin=finish):
                    run('TEST_CONTACT')
                commands = [c.args[0] for c in run.call_args_list]
                self.assertEqual(commands, [
                    'BOX_GO_TO_WASTEBIN', 'M109 S175', 'NOZZLE_CLEAN RETURN=0',
                    'M109 S140', 'TEST_FINISH_WARMUP',
                    'NOZZLE_CLEAN RETURN=0 SCRUB=0', 'TEST_CONTACT', 'M104 S0'])

    def test_precise_clean_restores_nozzle_target_after_failure(self):
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xyz'}
        self.heater.lookup_heater.return_value.get_temp.return_value = (
            25., 75.)
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.get_int.side_effect = lambda key, default=0, **kw: default
        command.get_float.side_effect = lambda key, default=None, **kw: default
        self.printer.gcode.run_script_from_command.side_effect = (
            lambda script: (_ for _ in ()).throw(RuntimeError('wipe failed'))
            if script == 'NOZZLE_CLEAN RETURN=0' else None)

        with self.assertRaisesRegex(RuntimeError, 'wipe failed'):
            self.wrapper.cmd_HOME_Z_PRECISE(command)

        self.printer.gcode.run_script_from_command.assert_any_call('M104 S75')

    def test_prepare_z_heats_once_for_tilt_and_precise_home(self):
        self.printer.objects['z_tilt'] = mock.Mock()
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xyz'}
        command = mock.Mock()
        command.get_int.side_effect = lambda key, default=0, **kw: default
        command.get_float.side_effect = (
            lambda key, default=None, **kw: 40. if key == 'BED_TEMP'
            else default)
        command.get_command_parameters.return_value = {'BED_TEMP': '40'}

        self.wrapper.cmd_PREPARE_Z(command)

        commands = [call.args[0] for call in
                    self.printer.gcode.run_script_from_command.call_args_list]
        self.assertEqual(commands, [
            'BED_MESH_CLEAR', 'M140 S40', 'HOME_IF_NEEDED AXIS=XYZ',
            *self.TOUCH_CLEAN[:-1], 'M190 S40',
            'Z_TILT_ADJUST_BASE SAMPLES=3',
            'HOME_Z_PRECISE CLEAN=0', 'M104 S0'])
        self.box.service_zone.manual_move.assert_called_once_with(
            [175., 175., None, None], 30.)
        self.assertEqual(self.printer.objects['toolhead'].dwell.call_args,
                         mock.call(2.0))

    def test_prepare_z_wipes_at_touch_temp_with_legacy_fallback(self):
        self.build(clean_fallback_temperature='220')
        command = mock.Mock()
        command.get_int.side_effect = lambda key, default=0, **kw: default
        command.get_float.side_effect = lambda key, default=None, **kw: default

        self.wrapper.cmd_PREPARE_Z(command)

        commands = [call.args[0] for call in
                    self.printer.gcode.run_script_from_command.call_args_list]
        self.assertEqual(commands, [
            'BED_MESH_CLEAR', 'HOME_IF_NEEDED AXIS=XYZ',
            'BOX_GO_TO_WASTEBIN', 'M109 S140', 'NOZZLE_CLEAN RETURN=0',
            'HOME_Z_PRECISE CLEAN=0', 'M104 S0'])

    def test_print_z_waits_at_wastebin_then_wipes_before_probing(self):
        warmup = self.printer.objects['k2_print_warmup'] = mock.Mock()
        warmup.max_chamber_target = 60.
        def initial(gcmd, value):
            self.printer.gcode.run_script_from_command.assert_not_called()
            self.assertEqual(value, 25.)
            return value
        warmup.initial_bed_temperature.side_effect = initial
        command = mock.Mock()
        command.get_int.side_effect = lambda key, default=0, **kw: default
        command.get_float.side_effect = (
            lambda key, default=None, **kw:
            {'BED_TEMP': 70., 'CHAMBER_TEMP': 50.,
             'INITIAL_BED_TEMP': 25.}.get(key, default))

        def run_warmup(gcmd, bed, chamber, park, prepare, *, initial_bed_temp):
            self.assertEqual((bed, chamber, park, initial_bed_temp),
                             (70., 50., True, 25.))

            def finish():
                self.box.service_zone.manual_move.assert_not_called()
                self.printer.gcode.run_script_from_command(
                    'TEST_FINISH_WARMUP')
                reactor = self.wrapper.reactor
                reactor.pause(reactor.monotonic() + .25)

            prepare(finish)

        warmup.warmup.side_effect = run_warmup
        self.wrapper.cmd_PREPARE_PRINT_Z(command)

        commands = [call.args[0] for call in
                    self.printer.gcode.run_script_from_command.call_args_list]
        self.assertEqual(commands, [
            'BED_MESH_CLEAR', 'HOME_IF_NEEDED AXIS=XYZ',
            'BOX_GO_TO_WASTEBIN', 'M109 S140', 'NOZZLE_CLEAN RETURN=0',
            'TEST_FINISH_WARMUP', 'NOZZLE_CLEAN RETURN=0 SCRUB=0',
            'HOME_Z_PRECISE CLEAN=0', 'M104 S140'])

    def test_print_preparation_keeps_touch_heat_only_after_success(self):
        warmup = self.printer.objects['k2_print_warmup'] = mock.Mock(
            max_chamber_target=60.)
        warmup.warmup.side_effect = lambda *args, **kwargs: args[-1]()
        command = GCodeCommand(self.printer.gcode, 'PREPARE_PRINT_Z', '',
                               {'BED_TEMP': '60'}, False)
        for fail in (False, True):
            with self.subTest(fail=fail):
                run = self.printer.gcode.run_script_from_command
                run.reset_mock()

                def execute(script):
                    if fail and script == 'HOME_Z_PRECISE CLEAN=0':
                        raise RuntimeError('contact failed')

                run.side_effect = execute
                if fail:
                    with self.assertRaisesRegex(RuntimeError, 'contact failed'):
                        self.wrapper.cmd_PREPARE_PRINT_Z(command)
                else:
                    self.wrapper.cmd_PREPARE_PRINT_Z(command)
                self.assertEqual(run.call_args.args[0],
                                 'M104 S0' if fail else 'M104 S140')

    def test_print_z_fresh_tilt_even_when_already_applied(self):
        printer = self.printer
        status = z_tilt.ZAdjustStatus(printer)
        printer.objects['z_tilt'] = mock.Mock(z_status=status)
        printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xyz'}
        warmup = printer.objects['k2_print_warmup'] = mock.Mock(
            max_chamber_target=60.)
        warmup.warmup.side_effect = lambda *args, **kwargs: args[-1]()
        run_script = printer.gcode.run_script_from_command

        def run(script):
            head = printer.objects['toolhead']
            if (script == 'HOME_IF_NEEDED AXIS=XYZ'
                    and 'z' not in head.get_status.return_value['homed_axes']):
                # Cold homing restores the saved bottom-alignment bias and
                # marks it applied before PREPARE_PRINT_Z prepares the nozzle.
                head.get_status.return_value = {'homed_axes': 'xyz'}
                status.check_retry_result('done')
            elif script == 'Z_TILT_ADJUST_BASE SAMPLES=3':
                status.reset()
                status.check_retry_result('done')

        run_script.side_effect = run

        def prepare(bed='60', chamber='0', **params):
            run_script.reset_mock()
            command = GCodeCommand(printer.gcode, 'PREPARE_PRINT_Z', '',
                                   dict(params, BED_TEMP=bed,
                                        CHAMBER_TEMP=chamber), False)
            self.wrapper.cmd_PREPARE_PRINT_Z(command)
            scripts = [call.args[0] for call in run_script.call_args_list]
            tilt = 'Z_TILT_ADJUST_BASE SAMPLES=3'
            self.assertEqual(scripts.count(tilt), 1)
            self.assertEqual(scripts.count('HOME_Z_PRECISE CLEAN=0'), 1)
            self.assertLess(scripts.index(tilt),
                            scripts.index('HOME_Z_PRECISE CLEAN=0'))
            self.assertEqual(scripts[-1], 'M104 S140')

        printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': ''}
        prepare()  # cold, with saved bias restored during HOME_IF_NEEDED
        prepare()  # warm, with freshly applied tilt
        prepare(bed='70')
        prepare(bed='70', chamber='40')
        printer.send_event('stepper_enable:motor_off')
        prepare(bed='70', chamber='40')
        status.stepper_enable_changed(0., False)
        prepare(bed='70', chamber='40')
        prepare(bed='70', chamber='40', TILT='1')
        prepare(bed='70', chamber='40', TILT='0')

    def test_print_z_initial_bed_temperature_always_probes_tilt(self):
        # START_PRINT supplies INITIAL_BED_TEMP in both probe profiles.
        for primary in (True, False):
            with self.subTest(primary=primary):
                self.build(primary=primary)
                printer = self.printer
                status = z_tilt.ZAdjustStatus(printer)
                printer.objects['z_tilt'] = mock.Mock(z_status=status)
                printer.objects['toolhead'].get_status.return_value = {
                    'homed_axes': 'xyz'}
                warmup = printer.objects['k2_print_warmup'] = mock.Mock(
                    max_chamber_target=60.)
                warmup.warmup.side_effect = lambda *args, **kwargs: args[-1]()
                run = printer.gcode.run_script_from_command
                for applied, extra, expected in (
                        (False, {}, 'Z_TILT_ADJUST_BASE SAMPLES=3'),
                        (True, {}, 'Z_TILT_ADJUST_BASE SAMPLES=3'),
                        (True, {'TILT': '0'}, 'Z_TILT_ADJUST_BASE SAMPLES=3'),
                        (True, {'TILT': '1'}, 'Z_TILT_ADJUST_BASE SAMPLES=3'),
                        (True, {'SAMPLES': '5'},
                         'Z_TILT_ADJUST_BASE SAMPLES=5')):
                    with self.subTest(applied=applied, extra=extra):
                        status.reset()
                        if applied:
                            status.check_retry_result('done')
                        run.reset_mock()
                        params = dict(extra, BED_TEMP='60', CHAMBER_TEMP='0',
                                      INITIAL_BED_TEMP='25')
                        command = GCodeCommand(printer.gcode, 'PREPARE_PRINT_Z',
                                               '', params, False)
                        self.wrapper.cmd_PREPARE_PRINT_Z(command)
                        scripts = [call.args[0] for call in run.call_args_list]
                        self.assertEqual([s for s in scripts
                                          if s.startswith(
                                              'Z_TILT_ADJUST_BASE')],
                                         [expected])
                        self.assertEqual(
                            scripts.count('HOME_Z_PRECISE CLEAN=0'), 1)
                        self.assertLess(scripts.index(expected),
                                        scripts.index('HOME_Z_PRECISE CLEAN=0'))

    def test_print_z_without_tilt_support_never_invokes_tilt(self):
        warmup = self.printer.objects['k2_print_warmup'] = mock.Mock(
            max_chamber_target=60.)
        warmup.warmup.side_effect = lambda *args, **kwargs: args[-1]()
        run = self.printer.gcode.run_script_from_command
        for flag in (None, '0', '1'):
            with self.subTest(tilt=flag):
                run.reset_mock()
                params = {'BED_TEMP': '45'}
                if flag is not None:
                    params['TILT'] = flag
                command = GCodeCommand(self.printer.gcode, 'PREPARE_PRINT_Z',
                                       '', params, False)
                self.wrapper.cmd_PREPARE_PRINT_Z(command)
                scripts = [call.args[0] for call in run.call_args_list]
                self.assertFalse(any(s.startswith('Z_TILT_ADJUST_BASE')
                                     for s in scripts))
                self.assertEqual(scripts.count('HOME_Z_PRECISE CLEAN=0'), 1)
                self.assertEqual(scripts[-1], 'M104 S140')

    def test_standalone_prepare_z_honors_explicit_no_tilt(self):
        self.printer.objects['z_tilt'] = mock.Mock()
        command = GCodeCommand(self.printer.gcode, 'PREPARE_Z', '',
                               {'TILT': '0'}, False)
        self.wrapper.cmd_PREPARE_Z(command)
        scripts = [call.args[0] for call in
                   self.printer.gcode.run_script_from_command.call_args_list]
        self.assertFalse(any(s.startswith('Z_TILT_ADJUST_BASE')
                             for s in scripts))
        self.assertEqual(scripts.count('HOME_Z_PRECISE CLEAN=0'), 1)
        self.assertEqual(scripts[-1], 'M104 S0')

    def test_current_xy_requires_known_xyz_before_cleaning(self):
        self.printer.objects['toolhead'].get_status.return_value = {
            'homed_axes': 'xy'}
        command = mock.Mock(error=RuntimeError)
        command.get_command_parameters.return_value = {}
        command.get_int.side_effect = (
            lambda key, default=0, **kw: 1 if key == 'CURRENT_XY'
            else default)
        with self.assertRaisesRegex(RuntimeError, 'Home XYZ'):
            self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.printer.gcode.run_script_from_command.assert_not_called()

    def test_precise_home_refuses_pause_before_cleaning(self):
        self.printer.objects["pause_resume"].is_paused = True
        command = mock.Mock()
        command.get_command_parameters.return_value = {}
        command.error.side_effect = lambda message: RuntimeError(message)
        with self.assertRaisesRegex(RuntimeError, "paused"):
            self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.wrapper.gcode.run_script_from_command.assert_not_called()
        self.printer.objects["toolhead"].manual_move.assert_not_called()

    def test_precise_home_rejects_hot_nozzle_before_motion(self):
        self.printer.objects['k2_homing_sequence'] = mock.Mock(
            probe_max_temperature=150.)
        heaters = self.printer.objects['heaters'] = mock.Mock()
        heaters.lookup_heater.return_value.get_temp.return_value = (160., 0.)
        command = mock.Mock(error=RuntimeError)
        command.get_command_parameters.return_value = {}
        command.get_int.side_effect = lambda key, default=0, **kw: default
        with self.assertRaisesRegex(RuntimeError, 'Cool the nozzle'):
            self.wrapper.cmd_HOME_Z_PRECISE(command)
        self.printer.gcode.run_script_from_command.assert_not_called()

    def test_scrub_requires_configured_service_zone_before_motion(self):
        gcmd = mock.Mock()
        gcmd.error = RuntimeError
        with self.assertRaisesRegex(RuntimeError, 'extended_zone_transform'):
            self.wrapper.cmd_PRTOUCH_SCRUB(gcmd)
        self.printer.gcode.run_script_from_command.assert_not_called()
        self.printer.objects['toolhead'].manual_move.assert_not_called()

    def test_current_xy_contact_command_requires_known_xyz(self):
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xy'}
        command = mock.Mock(error=RuntimeError)
        with self.assertRaisesRegex(RuntimeError, 'must home XYZ'):
            self.wrapper._cmd_HOME_Z_PRECISE(command, current_xy=True)
        toolhead.manual_move.assert_not_called()
        toolhead.set_position.assert_not_called()

    def test_precise_home_does_not_stack_hop_on_clearance(self):
        self.printer.objects['k2_homing_sequence'] = mock.Mock(
            clearance=7., travel_clearance=30., xy_service_speed=120.,
            has_trusted_z=lambda: False)
        self.printer.objects['z_align'] = mock.Mock(rise_slow_speed=10.)
        self.wrapper._check_operation = mock.Mock()
        self.wrapper._multi_sample_probe_z = mock.Mock(
            return_value=(0., [0.], [0.]))
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        toolhead.get_position.return_value = [120., 130., 30., 0.]
        command = mock.Mock(error=RuntimeError)
        command.get.side_effect = lambda key, default=None: default
        command.get_float.side_effect = lambda key, default=None, **kw: default
        self.wrapper._cmd_HOME_Z_PRECISE(command)
        moves = toolhead.manual_move.call_args_list
        self.assertEqual(moves[0].args[1], 120.)
        self.assertIsNone(moves[0].args[0][2])
        self.assertEqual(len(moves), 2)
        self.assertEqual(moves[1].args[0][2], 7.)
        self.assertEqual(moves[1].args[1], self.wrapper.lift_speed)
        toolhead.get_position.return_value = [120., 130., 30., 0.]
        self.wrapper.stage_contact_approach(toolhead)
        self.assertEqual(toolhead.manual_move.call_args.args[1], 10.)

    def test_current_xy_contact_uses_zero_without_home_xy_travel(self):
        wrapper = self.wrapper
        wrapper._check_operation = mock.Mock()
        wrapper.position_endstop = 1.25
        wrapper._multi_sample_probe_z = mock.Mock(
            return_value=(.3, [.29, .3, .31], [.29, .3, .31]))
        toolhead = self.printer.objects['toolhead']
        toolhead.get_status.return_value = {'homed_axes': 'xyz'}
        toolhead.get_position.side_effect = lambda: [120., 130., 5., 0.]
        command = mock.Mock(error=RuntimeError)
        command.get_float.side_effect = lambda key, default=None, **kw: default
        wrapper._cmd_HOME_Z_PRECISE(command, current_xy=True)
        self.assertEqual(toolhead.manual_move.call_args.args[0][2], 5.)
        rewritten = toolhead.set_position.call_args.args[0]
        self.assertAlmostEqual(rewritten[2], 4.7)
        for call in toolhead.manual_move.call_args_list:
            self.assertEqual(call.args[0][:2], [None, None])
        wrapper._multi_sample_probe_z.assert_called_once_with(
            command, expected_z=0.0)

    def test_precise_home_retries_one_false_early_contact(self):
        wrapper = self.wrapper
        wrapper._probe_one = mock.Mock(side_effect=[
            [0., 0., 4.6], [0., 0., .002], [0., 0., .003],
            [0., 0., .004]])
        wrapper._retract_home_sample = mock.Mock()
        result, collected, best = wrapper._multi_sample_probe_z(
            expected_z=0.)
        self.assertAlmostEqual(result, .003)
        self.assertEqual(collected, [.002, .003, .004])
        self.assertEqual(len(best), 3)

    def test_precise_home_rejects_repeatable_false_contact(self):
        wrapper = self.wrapper
        wrapper._probe_one = mock.Mock(side_effect=[
            [0., 0., 2.0], [0., 0., 2.0]])
        wrapper._retract_home_sample = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'outside 1.5mm'):
            wrapper._multi_sample_probe_z(expected_z=0.)
        self.assertEqual(wrapper._probe_one.call_count, 2)

    def test_precise_home_accepts_contact_at_deviation_limit(self):
        wrapper = self.wrapper
        wrapper._probe_one = mock.Mock(return_value=[0., 0., 1.5])
        wrapper._retract_home_sample = mock.Mock()
        result, _, _ = wrapper._multi_sample_probe_z(expected_z=0.)
        self.assertEqual(result, 1.5)

    def test_precise_home_approaches_without_blowing(self):
        wrapper = self.wrapper
        toolhead = self.printer.objects['toolhead']
        position = [175., 175., 175., 0.]
        toolhead.get_position.side_effect = lambda: list(position)
        events = []

        def move(target, speed):
            position[2] = target[2]
            events.append(('move', target[2], speed))

        toolhead.manual_move.side_effect = move
        model = self.printer.objects['fan'] = mock.Mock()
        side = self.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        model.fan.set_speed_from_command.side_effect = (
            lambda speed: events.append(('model', speed)))
        side.fan.set_speed_from_command.side_effect = (
            lambda speed: events.append(('side', speed)))
        wrapper.stage_contact_approach(toolhead, 0.)
        self.assertEqual(events, [('move', 15., 200.)])

    def test_regular_home_and_tilt_do_not_cycle_fans(self):
        wrapper = self.wrapper
        toolhead = self.printer.objects['toolhead']
        position = [175., 175., 175., 0.]
        toolhead.get_position.side_effect = lambda: list(position)
        toolhead.manual_move.side_effect = (
            lambda target, speed: position.__setitem__(2, target[2]))
        model = self.printer.objects['fan'] = mock.Mock()
        side = self.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        homing_obj = self.printer.objects['homing'] = mock.Mock()
        homing_obj.probing_move.return_value = [175., 175., 0.]
        gcmd = mock.Mock()
        for command in ('G28', 'Z_TILT_ADJUST'):
            gcmd.get_command.return_value = command
            wrapper.probing_move([175., 175., -3.], 1., gcmd)
        toolhead.manual_move.assert_called_once_with(
            [None, None, 15.], wrapper.home_travel_speed)
        for fan in (model.fan, side.fan):
            fan.set_speed_from_command.assert_not_called()

    def test_probe_failure_leaves_debris_fans_off(self):
        wrapper = self.wrapper
        model = self.printer.objects['fan'] = mock.Mock()
        side = self.printer.objects['fan_generic auxiliary_fan'] = mock.Mock()
        homing_obj = self.printer.objects['homing'] = mock.Mock()
        homing_obj.probing_move.side_effect = RuntimeError('probe stopped')
        gcmd = mock.Mock()
        gcmd.get_command.return_value = 'G28'
        with self.assertRaisesRegex(RuntimeError, 'probe stopped'):
            wrapper.probing_move([175., 175., -3.], 5., gcmd)
        for fan in (model.fan, side.fan):
            fan.set_speed_from_command.assert_not_called()

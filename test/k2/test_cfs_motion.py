# Service motion-state restoration must not silently fail.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
from contextlib import contextmanager
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras.motion_limits import saved_motion
from test_managed_homing import EventPrinter


class NozzleCleanCommandTests(unittest.TestCase):
    def _mock_tail_feed(self, engine):
        @contextmanager
        def feed(slot, generation):
            yield lambda: None
            engine.box.finish_tail(slot)

        engine.box.tail_ejection_feed = feed

    def test_tail_stays_at_chute_until_last_feed(self):
        from extras import box_change

        engine = mock.Mock()
        engine.box.tail_ejection_budget.return_value = 200.
        engine.box.filament_detected.side_effect = [True, True, False]
        engine.box.printhead_sensor_off = mock.MagicMock()
        engine.box.part_fan_override = mock.MagicMock()
        self._mock_tail_feed(engine)
        engine.purge_speed = 20.
        engine._purge_moves = box_change.BoxChangeEngine._purge_moves.__get__(
            engine)
        with mock.patch.object(box_change, 'activity'), mock.patch.object(
                box_change, 'service_extrude'):
            box_change.BoxChangeEngine._eject_tail(engine, None, None, 1, 0)
        calls = engine.box.flush_clean_snap.call_args_list
        self.assertEqual([c.kwargs['final_chunk'] for c in calls],
                         [False, False, True])

    def test_increased_tail_allowance_stops_when_sensor_clears(self):
        from extras import box_change
        for physical_tail in (200., 1408.8):
            with self.subTest(physical_tail=physical_tail):
                engine = mock.Mock()
                engine.box.tail_ejection_budget.return_value = 1428.8
                engine.box.printhead_sensor_off = mock.MagicMock()
                engine.box.part_fan_override = mock.MagicMock()
                self._mock_tail_feed(engine)
                engine.purge_speed = 20.
                engine._purge_moves = (
                    box_change.BoxChangeEngine._purge_moves.__get__(engine))
                moves = []
                engine.box.filament_detected.side_effect = (
                    lambda: sum(moves) < physical_tail)

                def extrude(_printer, _gcode, distance, *_args):
                    moves.append(distance)

                with mock.patch.object(box_change, "activity"), \
                        mock.patch.object(box_change, "service_extrude",
                                          side_effect=extrude):
                    box_change.BoxChangeEngine._eject_tail(
                        engine, None, None, 1, 0)
                if physical_tail == 200.:
                    self.assertEqual(moves[:-1], [100., 100.])
                else:
                    self.assertEqual(moves[:-2], [100.] * 14)
                    self.assertAlmostEqual(moves[-2], 28.8)
                self.assertAlmostEqual(moves[-1], 31.2)
                engine.box.drop_tail.assert_not_called()
                engine.box.finish_tail.assert_called_once_with(1)

    def test_asserted_sensor_stops_at_tail_budget_without_final_feed(self):
        from extras import box_change

        engine = mock.Mock()
        engine.box.tail_ejection_budget.return_value = 688.
        engine.box.tail_budget.return_value = 1848.  # old global allowance
        engine.box.filament_detected.return_value = True
        engine.box.printhead_sensor_off = mock.MagicMock()
        engine.box.part_fan_override = mock.MagicMock()
        self._mock_tail_feed(engine)
        engine.purge_speed = 20.
        engine._purge_moves = box_change.BoxChangeEngine._purge_moves.__get__(
            engine)
        with mock.patch.object(box_change, "activity"), mock.patch.object(
                box_change, "service_extrude") as extrude:
            with self.assertRaisesRegex(RuntimeError,
                                        "printhead sensor still detects"):
                box_change.BoxChangeEngine._eject_tail(engine, None, None,
                                                       1, 0)
        self.assertEqual([call.args[2] for call in extrude.call_args_list],
                         [100.] * 6 + [88.])
        self.assertEqual(len(engine.box.flush_clean_snap.call_args_list), 7)
        self.assertTrue(all(not call.kwargs["final_chunk"] for call in
                            engine.box.flush_clean_snap.call_args_list))
        engine.box.drop_tail.assert_called_once_with(ejection_failed=True)
        engine.box.finish_tail.assert_not_called()
        engine.gcode.run_script_from_command.assert_called_with(
            "RESTORE_GCODE_STATE NAME=box_tail_eject MOVE=0")

    def test_sensor_clear_at_exact_tail_budget_allows_final_feed(self):
        from extras import box_change

        engine = mock.Mock()
        engine.box.tail_ejection_budget.return_value = 188.
        engine.box.filament_detected.side_effect = [True, True, False]
        engine.box.printhead_sensor_off = mock.MagicMock()
        engine.box.part_fan_override = mock.MagicMock()
        self._mock_tail_feed(engine)
        engine.purge_speed = 20.
        engine._purge_moves = box_change.BoxChangeEngine._purge_moves.__get__(
            engine)
        with mock.patch.object(box_change, "activity"), mock.patch.object(
                box_change, "service_extrude") as extrude:
            box_change.BoxChangeEngine._eject_tail(engine, None, None, 1, 0)
        self.assertEqual([call.args[2] for call in extrude.call_args_list],
                         [100., 88., box_change.EXTERNAL_FEED_MM
                          + box_change.SNAP_RETRACT_MM])
        engine.box.drop_tail.assert_not_called()
        engine.box.finish_tail.assert_called_once_with(1)

    def test_cancelled_tail_ejection_restores_state_without_classifying(self):
        from extras import box_change

        engine = mock.Mock()
        engine.box.tail_ejection_budget.return_value = 688.
        engine.box.filament_detected.return_value = True
        engine.box.printhead_sensor_off = mock.MagicMock()
        engine.box.part_fan_override = mock.MagicMock()
        self._mock_tail_feed(engine)
        engine.purge_speed = 20.
        engine._purge_moves = box_change.BoxChangeEngine._purge_moves.__get__(
            engine)

        def cancel(*args):
            raise RuntimeError("cancelled")

        with mock.patch.object(box_change, "activity"), mock.patch.object(
                box_change, "service_extrude", side_effect=cancel):
            with self.assertRaisesRegex(RuntimeError, "cancelled"):
                box_change.BoxChangeEngine._eject_tail(engine, None, None,
                                                       1, 0)
        engine.box.drop_tail.assert_not_called()
        engine.box.finish_tail.assert_not_called()
        engine.box.flush_clean_snap.assert_not_called()
        engine.gcode.run_script_from_command.assert_called_with(
            "RESTORE_GCODE_STATE NAME=box_tail_eject MOVE=0")

    def test_only_final_purge_reverses_configured_approach(self):
        from extras.box import Box

        box = Box.__new__(Box)
        box.printer = mock.Mock()
        box.gcode = mock.Mock()
        box.service_zone = mock.Mock()
        box._clean_motion = mock.MagicMock()
        box.part_fan_override = mock.MagicMock()
        box.move_to_wastebin = mock.Mock()
        box._wipe_chute_and_brush = mock.Mock()
        box.clean_brush_y = 315.
        box.clean_shake = False
        box.wastebin_approach_x = 153.
        box.wastebin_approach_y = 299.
        box.clean_velocity = 12000.
        box.snap_fan_speed = 1.
        box.snap_fan_dwell_ms = 3000
        box.intermediate_release_dwell_ms = None
        box.retract_velocity = 3000.
        box.scrub_between_purge_chunks = False

        box.flush_clean_snap(final_chunk=False)
        box.service_zone.service_move.assert_not_called()
        box.flush_clean_snap(final_chunk=True)
        self.assertEqual([call.args[1] for call in
                          box._wipe_chute_and_brush.call_args_list],
                         [False, True])
        self.assertEqual(box.service_zone.service_move.call_args_list, [
            mock.call(x=153., velocity=12000.),
            mock.call(y=299., velocity=12000.),
        ])

    def test_scraper_only_pass_skips_pad(self):
        from extras.box import Box

        box = Box.__new__(Box)
        box.printer = mock.Mock()
        box.printer.lookup_object.return_value.get_position.return_value = (
            10., 20., 5., 0.)
        box.nozzle_clean = mock.Mock()
        box._prepare_nozzle_clean = mock.Mock(return_value=[10., 20., 5.])
        command = mock.Mock()
        command.get_int.side_effect = (
            lambda key, default=0, **_kw: 0 if key == 'SCRUB' else default)

        box.cmd_nozzle_clean(command)

        box.nozzle_clean.assert_called_once_with(scrub_pad=False)

    def test_returns_to_chute_row_before_final_scraper_strokes(self):
        from extras.box import Box

        box = Box.__new__(Box)
        box.service_zone = mock.Mock()
        box.clean_velocity = 9000.
        for model, brush, chute in (
            ('K2 Plus', (160., 170., 374.), (135., 160., 133., 378.)),
            ('K2 Pro', (157., 167., 327.), (138., 149., 124., 329.)),
        ):
            brush_left_x, brush_right_x, brush_y = brush
            box.clean_pad_left_x = brush_left_x
            box.clean_pad_right_x = brush_right_x
            box.clean_brush_y = brush_y
            left_x, right_x, purge_x, chute_y = chute
            box.clean_chute_left_x = left_x
            box.clean_chute_right_x = right_x
            box.wastebin_x = purge_x
            box.wastebin_y = chute_y
            sweep = [
                mock.call(x=right_x, y=chute_y, velocity=9000.),
                mock.call(x=purge_x, velocity=9000.),
            ]
            for scrub_pad in (True, False):
                with self.subTest(model=model, scrub_pad=scrub_pad):
                    box.service_zone.reset_mock()
                    box._wipe_chute_and_brush(box.service_zone, scrub_pad)
                    moves = box.service_zone.service_move.call_args_list
                    self.assertEqual(moves[:2], [
                        sweep[0], mock.call(x=left_x, velocity=9000.),
                    ])
                    self.assertEqual(moves[-6:], sweep * 3)
                    if scrub_pad:
                        self.assertEqual(moves[2], mock.call(
                            x=brush_left_x, y=brush_y, velocity=9000.,
                        ))
                        self.assertIn(mock.call(
                            x=brush_right_x, y=brush_y, velocity=9000.,
                        ), moves[3:-6])
                    else:
                        self.assertEqual(len(moves), 8)


class NozzleCleanClearanceTests(unittest.TestCase):
    def setUp(self):
        from extras.box import Box

        self.box = Box.__new__(Box)
        self.position = [150., 150., 0., 0.]
        self.status = {'homed_axes': 'xyz', 'axis_maximum': [350., 350., 350.]}
        self.events = []
        self.toolhead = mock.Mock()
        self.toolhead.get_position.side_effect = lambda: self.position[:]
        self.toolhead.get_status.side_effect = lambda now: self.status

        def lift(coord, speed):
            self.events.append(('lift', coord[2]))
            self.position[2] = coord[2]

        self.toolhead.manual_move.side_effect = lift
        self.homing = mock.Mock()
        self.homing.has_active_homing_session.return_value = False
        self.homing.is_homing_session_aborted.return_value = False
        self.align = mock.Mock()
        self.align.get_status.return_value = {'state': 'idle'}
        objects = {'toolhead': self.toolhead, 'homing': self.homing,
                   'z_align': self.align}
        self.objects = objects
        self.box.printer = mock.Mock()
        self.box.printer.lookup_object.side_effect = (
            lambda name, default=None: objects.get(name, default))
        self.box.reactor = mock.Mock()
        self.box.service_zone = mock.Mock()
        self.box.service_park_lift = 5.
        self.box.service_park_z_speed = 300.
        self.box.travel_velocity = 6000.
        self.box.wastebin_x, self.box.wastebin_y = 125., 329.
        self.box.nozzle_clean = mock.Mock(
            side_effect=lambda **kw: self.events.append(('clean',)))
        self.command = mock.Mock()
        self.command.get_int.side_effect = (
            lambda key, default=0, **kw: default)
        self.command.error.side_effect = lambda message: RuntimeError(message)

    def test_repeat_home_uses_existing_clearance_only_during_homing(self):
        self.objects['k2_homing_sequence'] = mock.Mock(travel_clearance=30.)
        for active, height, lift in ((True, 30., False), (True, 29., True),
                                     (False, 30., True), (True, 350., False)):
            self.homing.has_active_homing_session.return_value = active
            self.position[2] = height
            self.events.clear()
            self.box.cmd_nozzle_clean(self.command)
            expected = [('lift', height + 5.)] if lift else []
            self.assertEqual(self.events, expected + [('clean',)])

    def test_lifts_before_cleaning_at_bed_or_print_height(self):
        for height in (0., 100.):
            with self.subTest(height=height):
                self.position[2] = height
                self.events.clear()
                self.box.cmd_nozzle_clean(self.command)
                self.assertEqual(self.events,
                                 [('lift', height + 5.), ('clean',)])

    def test_insufficient_clearance_rejects_before_cleaning(self):
        self.position[2] = 348.
        with self.assertRaisesRegex(RuntimeError, 'clearance'):
            self.box.cmd_nozzle_clean(self.command)
        self.assertEqual(self.events, [])

    def test_unknown_axes_reject_before_motion(self):
        for axes in ('', 'x', 'xy', 'z'):
            with self.subTest(axes=axes):
                self.status['homed_axes'] = axes
                with self.assertRaisesRegex(RuntimeError, 'Home'):
                    self.box.cmd_nozzle_clean(self.command)
                self.assertEqual(self.events, [])

    def test_bottom_preparation_requires_active_unaborted_homing(self):
        self.status['homed_axes'] = 'xy'
        for active, state, aborted in (
                (False, 'prepared', False), (True, 'idle', False),
                (True, 'prepared', True)):
            with self.subTest(active=active, state=state, aborted=aborted):
                self.homing.has_active_homing_session.return_value = active
                self.homing.is_homing_session_aborted.return_value = aborted
                self.align.get_status.return_value = {'state': state}
                with self.assertRaisesRegex(RuntimeError, 'Home'):
                    self.box.cmd_nozzle_clean(self.command)
                self.assertEqual(self.events, [])
        self.homing.has_active_homing_session.return_value = True
        self.homing.is_homing_session_aborted.return_value = False
        self.align.get_status.return_value = {'state': 'prepared'}
        self.box.cmd_nozzle_clean(self.command)
        self.assertEqual(self.events, [('clean',)])

    def test_return_requires_known_z_even_during_bottom_preparation(self):
        self.status['homed_axes'] = 'xy'
        self.homing.has_active_homing_session.return_value = True
        self.align.get_status.return_value = {'state': 'prepared'}
        self.command.get_int.side_effect = (
            lambda key, default=0, **kw: 1 if key == 'RETURN' else default)
        with self.assertRaisesRegex(RuntimeError, 'Home'):
            self.box.cmd_nozzle_clean(self.command)
        self.assertEqual(self.events, [])

    def test_return_crosses_xy_before_lowering_z(self):
        self.command.get_int.side_effect = (
            lambda key, default=0, **kw: 1 if key == 'RETURN' else default)
        self.box.cmd_nozzle_clean(self.command)
        self.assertEqual(self.box.service_zone.manual_move.call_args_list, [
            mock.call([150., 150., None], 100.),
            mock.call([None, None, 0.], 5.),
        ])

    def test_failed_lift_prevents_cleaning(self):
        self.toolhead.manual_move.side_effect = RuntimeError('move failed')
        with self.assertRaisesRegex(RuntimeError, 'move failed'):
            self.box.cmd_nozzle_clean(self.command)
        self.box.nozzle_clean.assert_not_called()

    def test_already_at_chute_needs_no_additional_lift(self):
        self.position[:3] = [125., 329., 350.]
        self.box.cmd_nozzle_clean(self.command)
        self.assertEqual(self.events, [('clean',)])


class ServiceMotionTests(unittest.TestCase):
    def setUp(self):
        self.printer = EventPrinter()
        self.printer.objects['toolhead'].get_status.return_value = {
            'max_velocity': 300., 'max_accel': 3000.,
            'minimum_cruise_ratio': .5, 'square_corner_velocity': 5.}

        def command(text):
            if text.startswith('RESTORE_GCODE_STATE'):
                raise RuntimeError('state restore failed')

        self.printer.gcode.run_script_from_command.side_effect = command

    def test_print_prime_follows_final_temperature_wait(self):
        from extras.box_change import BoxChangeEngine

        engine = BoxChangeEngine.__new__(BoxChangeEngine)
        events = []
        engine._effective_temp = lambda slot: 210.
        engine._op_step = mock.Mock()
        engine._move_to_wastebin = lambda request: events.append('wastebin')
        engine._wait_for_temperature_target = (
            lambda *args, **kwargs: events.append('settle'))
        engine._prepare_filament = (
            lambda *args, **kwargs: events.append('prime') or True)
        engine._check_abort = mock.Mock()
        request = SimpleNamespace(settled_temperature=None,
                                  prepared_filament=False)
        engine._wait_for_final_temperature(None, 0, 0, request, prime=True)
        self.assertEqual(events, ['wastebin', 'settle', 'prime'])
        self.assertTrue(request.prepared_filament)

    def test_hot_purge_reprime_follows_cooling(self):
        from extras.box_change import BoxChangeEngine

        engine = BoxChangeEngine.__new__(BoxChangeEngine)
        events = []
        engine._effective_temp = lambda slot: 210.
        engine._op_step = mock.Mock()
        engine._move_to_wastebin = mock.Mock()
        engine._wait_for_temperature_target = (
            lambda *args, **kwargs: events.append('settle'))
        engine._prepare_filament = (
            lambda *args, **kwargs: events.append('prime') or True)
        engine._check_abort = mock.Mock()
        request = SimpleNamespace(settled_temperature=None,
                                  prepared_filament=False)
        engine._wait_for_final_temperature(
            None, 0, 0, request, purge_temperature=230.)
        self.assertEqual(events, ['settle', 'prime'])
        engine._prepare_filament = mock.Mock()
        engine._start_heat = mock.Mock()
        engine._wait_for_temperature = mock.Mock()
        engine._wait_for_final_temperature(
            None, 0, 0, request, purge_temperature=213.)
        engine._prepare_filament.assert_not_called()

    def test_zero_chute_flush_uses_target_temperature(self):
        from extras.box_change import BoxChangeEngine, ChangeRequest

        engine = BoxChangeEngine.__new__(BoxChangeEngine)
        engine.flush_multiplier = 1.
        engine._effective_temp = lambda slot: {0: 240., 1: 210.}[slot]
        engine._purge_plan = lambda *args: (100., 'fallback')
        engine.box = SimpleNamespace(
            is_valid_slot=lambda slot: slot in (0, 1),
            hotend_filament=lambda: None)
        request = ChangeRequest(1, 0, True, True, chute_flush_volume=0.)
        self.assertEqual(engine._flush_temperature(0, 1, request), 210.)

    def test_purge_temperature_survives_hotend_record_update(self):
        from extras.box_change import BoxChangeEngine, ChangeRequest

        engine = BoxChangeEngine.__new__(BoxChangeEngine)
        engine.flush_multiplier = 1.
        recorded = {'temperature': 240.}
        engine.box = mock.Mock()
        engine.box.is_valid_slot.return_value = True
        engine.box.is_physical_slot.return_value = True
        engine.box.hotend_feed_pending.return_value = False
        engine.box.hotend_filament.side_effect = lambda: recorded
        engine._effective_temp = lambda slot, source=False: 210.
        engine._purge_plan = lambda *args: (20., 'change')
        engine._target_ready = lambda *args: True
        engine._same_slot_material_changed = lambda *args: True
        engine._print_needs_prime = lambda: False
        engine._check_abort = mock.Mock()
        engine._capture_service_origin = mock.Mock()
        engine._commit_loaded_slot = mock.Mock()
        engine._op_step = mock.Mock()
        engine._info = mock.Mock()
        engine._slot_label = lambda *args: 'slot'
        engine._print_epoch = lambda: 1.
        engine.mapping_filename = None
        engine.prepared_epoch = None

        def prepare(*args, **kwargs):
            recorded['temperature'] = 210.
            return True

        engine._prepare_filament = prepare
        engine._wait_for_final_temperature = mock.Mock()
        request = ChangeRequest(0, 0, True, True)
        live = SimpleNamespace(loaded_slot=0)
        engine._execute(None, request, live, 0, False)
        self.assertEqual(
            engine._wait_for_final_temperature.call_args.kwargs[
                'purge_temperature'], 240.)
        self.assertTrue(request.final_prime_pending)

    def test_restore_failure_turns_success_into_shutdown_and_error(self):
        with self.assertRaisesRegex(RuntimeError, 'state restore failed'):
            with saved_motion(self.printer, self.printer.gcode, 'test_service'):
                pass
        self.assertIn('restore service motion', self.printer.shutdown)

    def test_clean_motion_sets_and_restores_acceleration(self):
        from extras.box import Box

        box = Box.__new__(Box)
        box.printer = self.printer
        box.gcode = self.printer.gcode
        run = box.gcode.run_script_from_command
        run.side_effect = None

        with box._clean_motion('test_clean'):
            self.assertIn('ACCEL=5000', run.call_args.args[0].split())

        restore_limits = run.call_args_list[-2].args[0]
        self.assertIn('ACCEL=3000', restore_limits.split())

    def test_restore_failure_preserves_original_operation_error(self):
        with self.assertRaisesRegex(ValueError, 'original operation error'):
            with saved_motion(self.printer, self.printer.gcode, 'test_service'):
                raise ValueError('original operation error')
        self.assertIn('restore service motion', self.printer.shutdown)

    def test_service_extrusion_uses_native_limits_and_restores_flow(self):
        from types import SimpleNamespace
        from unittest import mock
        from extras.box_change import BoxChangeEngine
        from extras.gcode_move import GCodeMove
        from gcode import GCodeCommand
        from kinematics.extruder import PrinterExtruder

        for flow in (.5, 1.5):
            native = GCodeMove.__new__(GCodeMove)
            native.last_position = [0.] * 4
            native.base_position = [0.] * 4
            native.homing_position = [0.] * 4
            native.absolute_coord = native.allow_absolute_extrude = True
            native.extrude_factor = flow
            native.speed_factor, native.speed = 1. / 60., 25.
            native.saved_states = {}
            native.axis_map = dict(zip('XYZE', range(4)))
            extruder = PrinterExtruder.__new__(PrinterExtruder)
            extruder.printer = self.printer
            extruder.heater = SimpleNamespace(can_extrude=True)
            extruder.max_e_dist = 50.
            extruder.max_e_velocity, extruder.max_e_accel = 100., 1000.
            self.printer.objects['extruder'] = extruder
            physical = []

            def move(position, speed):
                delta = position[3] - sum(physical)
                candidate = SimpleNamespace(
                    axes_d=[0., 0., 0., delta], axes_r=[0., 0., 0., 1.],
                    limit_speed=lambda *args: None)
                extruder.check_move(candidate, 3)
                physical.append(delta)

            native.move_with_transform = move
            gcode = self.printer.gcode

            def script(text):
                for line in text.splitlines():
                    words = line.split()
                    command = words[0]
                    if command == 'SET_VELOCITY_LIMIT':
                        continue
                    if command == '_RETRACT_WIPE':
                        native.extrude_factor = 1.
                        raise RuntimeError('cleaning failed')
                    params = dict(word.split('=', 1) if '=' in word
                                  else (word[0], word[1:])
                                  for word in words[1:])
                    gcmd = GCodeCommand(gcode, command, line, params, False)
                    getattr(native, 'cmd_' + command)(gcmd)

            gcode.run_script_from_command.side_effect = script
            engine = BoxChangeEngine.__new__(BoxChangeEngine)
            engine.printer, engine.gcode = self.printer, gcode
            engine.box = SimpleNamespace(fault_generation=0)
            engine._check_abort = mock.Mock()
            engine._relative_extrude('test_flow', 125., 1200.)
            self.assertEqual(physical, [50., 50., 25.])
            self.assertEqual(native.extrude_factor, flow)
            self.assertTrue(native.allow_absolute_extrude)

            self.assertFalse(engine._runout_retract_wipe())
            self.assertEqual(native.extrude_factor, flow)
            self.assertTrue(native.allow_absolute_extrude)

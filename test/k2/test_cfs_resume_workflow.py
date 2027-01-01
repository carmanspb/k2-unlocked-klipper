# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
import unittest
from types import SimpleNamespace
from unittest import mock

import test_managed_homing  # Initializes the Klipper test path.
from extras.box_change import BoxChangeEngine


class ResumeWorkflowTest(unittest.TestCase):
    def setUp(self):
        self.engine = BoxChangeEngine.__new__(BoxChangeEngine)
        engine = self.engine
        engine.box = SimpleNamespace(
            last_loaded_slot=1, fault_generation=0,
            runout_defer_active=False, path_conflict=None,
            pause_retract_speed=360., pause_standby_temperature=140.,
            pause_resume_prime_length=2.5,
            wastebin_x=10., wastebin_y=10.,
            is_valid_slot=lambda slot: slot == 1,
            filament_detected=lambda: True,
            hotend_feed_pending=lambda slot: False,
            move_to_wastebin=mock.Mock(),
            nozzle_clean=mock.Mock(),
            _zone=lambda: SimpleNamespace(service_position=lambda: (20., 20.)),
        )
        motion = SimpleNamespace(
            saved_states={'PAUSE_STATE': {'last_position': [0., 0., 1.]}},
            last_position=[20., 20., 6.],
        )
        engine.printer = SimpleNamespace(lookup_object=lambda name: motion)
        engine.gcode = SimpleNamespace(run_script_from_command=mock.Mock())
        engine.active_tool = 0
        engine.active_slot = 1
        engine.resume_prepared = False
        engine.pause_retract = None
        engine.pause_prime_completed = False
        engine.pause_service_needs_clean = False
        engine._refuse_path_conflict = mock.Mock()
        engine.resume_check = mock.Mock()
        engine._resume_temperature = lambda slot: 210.
        engine._op_start = mock.Mock()
        engine._op_step = mock.Mock()
        engine._op_end = mock.Mock()
        engine.running_operation = mock.Mock(return_value=None)
        engine._check_abort = mock.Mock()
        engine._wait_for_temperature_target = mock.Mock(return_value=0.)
        engine._prepare_filament = mock.Mock(return_value=True)
        engine._relative_extrude = mock.Mock()
        engine._clean_after_temperature_wait = mock.Mock()
        engine.repush_after_filament_prepare = mock.Mock()
        self.gcmd = SimpleNamespace(error=lambda message: RuntimeError(message))

    def test_unknown_sensor_blocks_resume_before_recovery_or_motion(self):
        for external in (False, True):
            for prepared in (False, True):
                for unknown in (None, RuntimeError("Sensor unavailable")):
                    with self.subTest(external=external, prepared=prepared,
                                      unknown=unknown):
                        self.setUp()
                        engine = self.engine
                        engine.box.external_slot = 1 if external else 99
                        engine.resume_prepared = prepared
                        engine.box.runout_defer_active = True
                        sensor = mock.Mock()
                        if unknown is None:
                            sensor.return_value = None
                        else:
                            sensor.side_effect = unknown
                        engine.box.filament_detected = sensor
                        with self.assertRaisesRegex(RuntimeError,
                                                    "[Uu]navailable"):
                            engine.prepare_resume(self.gcmd)
                        engine.resume_check.assert_not_called()
                        engine.box.move_to_wastebin.assert_not_called()
                        engine._wait_for_temperature_target.assert_not_called()
                        engine._prepare_filament.assert_not_called()
                        engine.box.nozzle_clean.assert_not_called()

    def test_sensor_loss_during_resume_preparation_keeps_pause(self):
        for lost_at in ("after_recovery", "after_heat", "after_clean"):
            for external in (False, True):
                with self.subTest(lost_at=lost_at, external=external):
                    self.setUp()
                    engine = self.engine
                    engine.box.external_slot = 1 if external else 99
                    engine.resume_prepared = True
                    good_reads = {"after_recovery": 1, "after_heat": 2,
                                  "after_clean": 3}[lost_at]
                    engine.box.filament_detected = mock.Mock(
                        side_effect=[True] * good_reads + [None])
                    with self.assertRaisesRegex(RuntimeError, "unavailable"):
                        engine.prepare_resume(self.gcmd)
                    engine._op_end.assert_not_called()
                    engine._relative_extrude.assert_not_called()
                    if lost_at != "after_clean":
                        engine.box.nozzle_clean.assert_not_called()
                    if lost_at != "after_recovery":
                        engine.gcode.run_script_from_command.assert_called_with(
                            "M104 S140")
                    self.assertEqual(engine.resume_check.call_count, 1)

    def test_known_empty_cfs_with_deferred_runout_can_resume(self):
        engine = self.engine
        engine.box.external_slot = 99
        engine.box.runout_defer_active = True
        engine.box.filament_detected = lambda: False
        engine.pause_retract = 2.
        engine.prepare_resume(self.gcmd)
        engine._relative_extrude.assert_not_called()
        engine._op_end.assert_called_once()

    def test_empty_external_spool_cannot_use_deferred_cfs_resume(self):
        engine = self.engine
        engine.box.external_slot = engine.box.last_loaded_slot
        engine.box.runout_defer_active = True
        engine.box.filament_detected = lambda: False
        engine.pause_retract = 2.
        with self.assertRaisesRegex(RuntimeError, "external spool"):
            engine.prepare_resume(self.gcmd)
        engine.box.move_to_wastebin.assert_not_called()
        engine._wait_for_temperature_target.assert_not_called()
        engine.box.filament_detected = lambda: True
        engine.prepare_resume(self.gcmd)
        engine.box.nozzle_clean.assert_called_once()

    def test_ordinary_resume_primes_then_wipes_at_chute(self):
        self.engine.pause_retract = 2.
        actions = mock.Mock()
        actions.attach_mock(self.engine.box.move_to_wastebin, "park")
        actions.attach_mock(self.engine._wait_for_temperature_target, "wait")
        actions.attach_mock(self.engine._relative_extrude, "extrude")
        actions.attach_mock(self.engine.box.nozzle_clean, "wipe")

        self.engine.prepare_resume(self.gcmd)

        self.engine._prepare_filament.assert_not_called()
        self.assertEqual(actions.mock_calls, [
            mock.call.park(),
            mock.call.wait(210., 0),
            mock.call.extrude("cfs_prime_after_pause", 4.5, 360.),
            mock.call.wipe(),
        ])
        self.assertEqual(self.engine.pause_retract, 0.)
        self.assertEqual(self.engine.resume_check.call_count, 2)

    def test_zero_pause_retract_still_gets_the_extra_prime(self):
        self.engine.pause_retract = 0.

        self.engine.prepare_resume(self.gcmd)

        self.engine._relative_extrude.assert_called_once_with(
            "cfs_prime_after_pause", 2.5, 360.)
        self.engine.box.nozzle_clean.assert_called_once()

    def test_retry_after_failed_wipe_does_not_prime_twice(self):
        self.engine.pause_retract = 2.
        self.engine.box.nozzle_clean.side_effect = [
            RuntimeError("wipe failed"), None,
        ]

        with self.assertRaisesRegex(RuntimeError, "wipe failed"):
            self.engine.prepare_resume(self.gcmd)
        self.engine.prepare_resume(self.gcmd)

        self.engine._relative_extrude.assert_called_once()
        self.assertEqual(self.engine.box.nozzle_clean.call_count, 2)

    def test_prepared_paused_change_does_not_prime_again(self):
        self.engine.resume_prepared = True
        self.engine.box._zone = lambda: SimpleNamespace(
            service_position=lambda: (10., 10.))

        self.engine.prepare_resume(self.gcmd)

        self.engine._prepare_filament.assert_not_called()
        self.engine.box.move_to_wastebin.assert_not_called()
        self.engine._relative_extrude.assert_not_called()
        self.engine.complete_pause_resume()
        self.engine.repush_after_filament_prepare.assert_called_once_with()
        self.assertFalse(self.engine.resume_prepared)

    def test_prepared_filament_after_service_is_reparked_and_cleaned(self):
        for slot, external, moved, extruded in (
                (1, 99, True, False), (99, 99, True, False),
                (1, 99, False, True), (99, 99, False, True)):
            with self.subTest(slot=slot, moved=moved, extruded=extruded):
                self.setUp()
                engine = self.engine
                engine.resume_prepared = True
                engine.pause_service_needs_clean = extruded
                engine.box.last_loaded_slot = slot
                engine.box.external_slot = external
                engine.box.is_valid_slot = lambda s: s == slot
                engine.box._zone = lambda: SimpleNamespace(
                    service_position=lambda: ((20., 20.) if moved
                                              else (10., 10.)))
                engine.prepare_resume(self.gcmd)
                engine.box.move_to_wastebin.assert_called_once()
                engine.box.nozzle_clean.assert_called_once()
                engine._prepare_filament.assert_not_called()
                engine._relative_extrude.assert_not_called()
                self.assertFalse(engine.pause_service_needs_clean)

    def test_unprepared_path_primes_at_chute_on_resume(self):
        self.engine.prepare_resume(self.gcmd)

        self.engine.box.move_to_wastebin.assert_called_once_with()
        self.engine._prepare_filament.assert_called_once_with(
            self.gcmd, 1, 1, allow_purge=False, prime_reason='resume',
            prepared_temperature=210., fault_generation=0, force_prime=True)
        self.engine._relative_extrude.assert_not_called()

    def test_pending_hotend_feed_still_primes_after_paused_change(self):
        self.engine.resume_prepared = True
        self.engine.box.hotend_feed_pending = lambda slot: True

        self.engine.prepare_resume(self.gcmd)

        self.engine._prepare_filament.assert_called_once()

    def test_recovery_prepared_during_resume_is_not_primed_twice(self):
        def finish_recovery(_gcmd, retry=False):
            if retry:
                self.engine.resume_prepared = True
                self.engine.box._zone = lambda: SimpleNamespace(
                    service_position=lambda: (10., 10.))

        self.engine.resume_check.side_effect = finish_recovery

        self.engine.prepare_resume(self.gcmd)

        self.engine._prepare_filament.assert_not_called()
        self.engine.box.move_to_wastebin.assert_not_called()


if __name__ == '__main__':
    unittest.main()

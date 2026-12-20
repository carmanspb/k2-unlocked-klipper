import unittest
from types import SimpleNamespace
from unittest import mock

from test_managed_homing import EventPrinter
from extras.print_watch_motion import PrintWatchMotion
from extras.virtual_sdcard import VirtualSD


class PrintWatchMotionTest(unittest.TestCase):
    def setUp(self):
        self.printer = EventPrinter()
        self.motion = PrintWatchMotion(self.printer)
        self.motion.now = lambda: 1.
        self.motion.sd = SimpleNamespace(
            dispatch_line="G1 X10 E2", dispatch_feature="outer wall")
        self.motion.lease = 20.
        self.motion.start()

    def move(self, start, distance, xy=True, line="G1 X10 E2"):
        self.motion.sd.dispatch_line = line
        move = SimpleNamespace(
            axes_d=(10. if xy else 0., 0., 0., distance),
            axes_r=(1. if xy else 0., 0., 0., distance / 10.),
            accel_t=.25, cruise_t=.5, decel_t=.25,
            start_v=0., cruise_v=13.333333333333334,
            accel=53.333333333333336, timing_callbacks=[])
        self.motion.observe_move(move)
        for callback in move.timing_callbacks:
            callback(start + 1.)
        return move

    def test_queued_e_is_counted_only_as_mcu_time_advances(self):
        self.motion._integrate(1.)
        self.move(2., 2.)
        self.motion._integrate(1.9)
        self.assertEqual(self.motion.forward, 0.)
        self.motion._integrate(2.25)
        self.assertAlmostEqual(self.motion.forward, 1. / 3.)
        self.motion._integrate(3.)
        self.assertAlmostEqual(self.motion.forward, 2.)

    def test_common_slicer_roles_and_unmarked_or_purge_moves(self):
        cases = (("; FEATURE: Outer wall", True),
                 (";TYPE:External perimeter", True),
                 (";TYPE:WALL-OUTER", True),
                 (" ;FEATURE: Internal solid infill", True),
                 (";TYPE:PRIME-TOWER", False),
                 ("; FEATURE: Wipe tower", False),
                 (";TYPE:Custom", False),
                 ("; a generic comment", False))
        for index, (feature, allowed) in enumerate(cases):
            with self.subTest(feature=feature):
                VirtualSD._observe_dispatch_line(self.motion.sd, feature)
                self.motion._integrate(float(index))
                was_forward = self.motion.forward
                self.move(float(index), 2.)
                self.motion._integrate(float(index + 1))
                self.assertAlmostEqual(self.motion.forward - was_forward,
                                       2. if allowed else 0.)

    def test_retract_unretract_travel_and_manual_or_macro_moves(self):
        self.motion._integrate(0.)
        self.move(0., -2., xy=False, line="G1 E-2")
        self.move(1., 2., xy=False, line="G1 E2")
        self.move(2., 0., line="G0 X10")
        self.move(3., 2., line=None)
        self.move(4., 2., line="CFS_PURGE_AT_CHUTE")
        self.move(5., 2., line="G01X10E2")
        self.motion._integrate(6.)
        self.assertAlmostEqual(self.motion.forward, 2.)
        self.assertEqual(self.motion.excluded, 2)

    def test_sliced_arcs_and_firmware_retraction(self):
        self.motion.arcs = True
        self.motion.firmware_retraction = True
        self.motion._integrate(0.)
        self.move(0., -2., xy=False, line="G10")
        self.move(1., 2., xy=False, line="G11")
        self.move(2., 3., line="G2 X12 Y5 I2 J0 E3")
        self.move(3., 4., line="G3 X12 Y0 I0 J-2 E4")
        self.motion._integrate(4.)
        self.assertAlmostEqual(self.motion.forward, 7.)
        self.assertEqual(self.motion.excluded, 0)

    def test_purge_clears_retraction_debt_and_marks_interval_excluded(self):
        self.motion._integrate(0.)
        self.move(0., -2., xy=False, line="G1 E-2")
        self.motion.sd.dispatch_feature = "prime tower"
        self.move(1., 15., xy=False, line="G1 E15")
        self.motion.sd.dispatch_feature = "outer wall"
        self.move(2., 2.)
        self.motion._integrate(3.)
        self.assertAlmostEqual(self.motion.forward, 2.)
        self.assertEqual(self.motion.excluded, 1)
        self.assertEqual(self.motion.debt, 0.)

    def test_interrupt_invalidates_motion_already_queued(self):
        self.move(1., 2.)
        self.motion.interrupt()
        self.motion._integrate(1.)
        self.motion._integrate(2.)
        self.assertEqual(self.motion.forward, 0.)
        self.assertGreater(self.motion.excluded, 0)

    def test_wrong_path_and_missing_encoder_do_not_publish_a_sample(self):
        stepper = mock.Mock()
        extruder = mock.Mock(extruder_stepper=stepper)
        extruder.get_trapq.return_value = stepper.stepper.get_trapq.return_value
        self.motion.toolhead = mock.Mock()
        self.motion.toolhead.get_extruder.return_value = extruder
        self.motion.mcu = mock.Mock()
        self.motion.mcu.estimated_print_time.side_effect = lambda stamp: stamp
        self.printer.objects["print_stats"] = SimpleNamespace(state="printing")
        self.printer.objects["pause_resume"] = None
        box = SimpleNamespace(tracking_owner=SimpleNamespace(slot=1, epoch=4),
                              external_slot=16, operation_depth=0,
                              runout_active=False)
        snap = SimpleNamespace(loaded_slot=16, data_ready=True,
                               filament_detected=True, conflict=None,
                               tracking=True, status_code=0, encoder_mm=None,
                               encoder_reply_time=2., encoder_request_time=1.)
        self.motion.poll_sample(box, snap)
        self.assertEqual(self.motion.sample["state"], "unavailable")
        snap.loaded_slot = 1
        self.motion.poll_sample(box, snap)
        self.assertEqual(self.motion.sample["state"], "unknown")
        snap.encoder_mm = 0.
        self.motion.poll_sample(box, snap)
        self.assertEqual(self.motion.sample["state"], "waiting_for_deposition")
        self.move(1.5, 2., xy=False, line="CFS_PURGE_AT_CHUTE")
        snap.encoder_request_time = 2.5
        snap.encoder_reply_time = 2.6
        self.motion.poll_sample(box, snap)
        self.assertEqual(self.motion.sample["state"], "waiting_for_deposition")
        self.move(2.6, 2.)
        snap.encoder_request_time = 3.6
        snap.encoder_reply_time = 3.7
        self.motion.poll_sample(box, snap)
        self.assertEqual(self.motion.sample["state"], "sample")
        self.assertEqual(self.motion.sample["request_time"], 3.6)
        gcode = self.printer.objects["gcode"]
        gcode.run_script_from_command.assert_not_called()

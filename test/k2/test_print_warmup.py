# Regression tests for the two print warmup paths.
# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.

import unittest
from unittest import mock

from test_thermal_supervision import config_for
from test_managed_homing import EventPrinter
from extras.k2_print_warmup import load_config, load_config_prefix
from extras.heaters import ControlPID, PrinterHeaters
from extras.display_status import DisplayStatus
from gcode import CommandError, GCodeDispatch, PrintCancelled


class WarmupCommandRegistrationTest(unittest.TestCase):
    def test_warmup_commands_register_with_klipper(self):
        printer = EventPrinter()
        printer.config_error = RuntimeError
        printer.get_start_args = lambda: {}
        printer.get_reactor = mock.Mock()
        gcode = GCodeDispatch(printer)
        printer.objects["gcode"] = gcode

        load_config(config_for(printer, "k2_print_warmup"))

        self.assertIn("PRINT_WARMUP", gcode.ready_gcode_handlers)
        self.assertIn("WAIT_FOR_CHAMBER", gcode.ready_gcode_handlers)


class PrintWarmupTest(unittest.TestCase):
    def setUp(self):
        self.printer = printer = EventPrinter()
        printer.command_error = RuntimeError
        printer.objects["pause_resume"].cancel_request_pending = False
        self.sd = printer.objects["virtual_sdcard"] = mock.Mock()
        self.sd.is_dispatching_print_warmup.return_value = True
        self.sd.get_status.return_value = {"progress": 0.}
        printer.is_shutdown = lambda: False
        printer.objects["gcode"] = mock.Mock()
        self.reactor = mock.Mock()
        self.now = 0.
        self.reactor.monotonic.side_effect = lambda: self.now
        self.reactor.pause.side_effect = self.advance
        printer.get_reactor = lambda: self.reactor
        self.warmup = load_config(config_for(printer, "k2_print_warmup",
                                             {"soak_seconds": "90"}))
        assist = "k2_print_warmup chamber_assist"
        printer.objects[assist] = load_config_prefix(config_for(
            printer, assist, {"bed_temperature": 105, "timeout": 10}))
        self.bed = mock.Mock(max_temp=120)
        self.bed.check_busy.return_value = False
        self.target = 0.
        self.bed.set_temp.side_effect = self.set_bed
        self.bed.get_temp.side_effect = lambda now: (self.target, self.target)
        self.chamber_ready = 3.
        self.chamber = mock.Mock()
        self.chamber.get_temp.side_effect = (
            lambda now: (50. if now >= self.chamber_ready else 25., 50.))
        self.heaters = printer.objects["heaters"] = mock.Mock()
        self.heaters.lookup_heater.side_effect = {
            "heater_bed": self.bed, "chamber_heater": self.chamber}.__getitem__
        self.toolhead = printer.objects["toolhead"] = mock.Mock()
        self.toolhead.get_status.return_value = {"homed_axes": "xyz"}
        self.toolhead.get_position.return_value = [175., 175., 5., 0.]
        rails = [mock.Mock(), mock.Mock(), mock.Mock()]
        rails[2].get_range.return_value = (0., 350.)
        rails[2].get_homing_info.return_value.speed = 5.
        self.toolhead.get_kinematics.return_value.rails = rails
        self.auxiliary = mock.Mock()
        printer.objects["fan_generic auxiliary_fan"] = self.auxiliary

    def advance(self, now):
        self.now = now
        return now

    def set_bed(self, target):
        self.target = target

    def run_warmup(self, bed, chamber=0., park=0):
        command = mock.Mock()
        command.get_float.side_effect = (
            lambda key, *args, **kwargs: {"BED_TEMP": bed,
                                         "CHAMBER_TEMP": chamber,
                                         "PARK_BED": park}[key])
        command.get_int.side_effect = lambda key, *args, **kwargs: park
        command.error.side_effect = lambda message: RuntimeError(message)
        self.warmup.cmd_PRINT_WARMUP(command)
        return command

    def display_activity(self):
        display = DisplayStatus(config_for(self.printer, "display_status"))
        self.printer.objects["display_status"] = display
        return display

    def adaptive_warmup(self):
        return load_config(config_for(self.printer, "k2_print_warmup"))

    def test_adaptive_bed_soak_boundaries_and_cooling(self):
        self.warmup = self.adaptive_warmup()
        for initial, expected in (
                (70., 0.), (67.01, 0.), (67., 60.), (61., 90.),
                (55., 120.), (54.99, 150.), (25., 150.),
                (72.99, 0.), (73., 0.), (85., 0.), (86., 0.)):
            with self.subTest(initial=initial):
                self.now = self.target = 0.
                self.bed.get_temp.side_effect = (
                    lambda now: (initial if not self.target else self.target,
                                 self.target))
                self.bed.check_busy.return_value = False
                self.run_warmup(70.)
                self.assertEqual(self.now, expected)

    def test_adaptive_skip_still_waits_for_pid_settling(self):
        self.warmup = self.adaptive_warmup()
        self.bed.get_temp.side_effect = lambda now: (69., self.target)
        self.bed.check_busy.side_effect = lambda now: now < 5.
        self.run_warmup(70.)
        self.assertEqual(self.now, 5.)

    def test_adaptive_hot_bed_waits_for_cooling_without_extra_hold(self):
        self.warmup = self.adaptive_warmup()
        self.bed.get_temp.side_effect = (
            lambda now: (90. if now < 5. else self.target, self.target))
        self.bed.check_busy.side_effect = lambda now: now < 5.
        self.run_warmup(70.)
        self.assertEqual(self.now, 5.)

    def test_explicit_fixed_soak_overrides_adaptive_duration(self):
        for fixed in (0., 35.):
            with self.subTest(fixed=fixed):
                self.warmup = load_config(config_for(
                    self.printer, "k2_print_warmup",
                    {"soak_seconds": str(fixed)}))
                self.now = self.target = 0.
                self.bed.get_temp.side_effect = (
                    lambda now: (25. if not self.target else self.target,
                                 self.target))
                self.run_warmup(70.)
                self.assertEqual(self.now, fixed)

    def test_initial_snapshot_from_print_start_survives_heat_and_homing(self):
        self.warmup = self.adaptive_warmup()
        self.target = 70.
        self.bed.get_temp.side_effect = lambda now: (70., self.target)
        self.reactor.NEVER = float("inf")
        def prepare(finish):
            sample = self.reactor.register_timer.call_args.args[0]
            sample(self.now)
            self.advance(40.)
            finish()
        self.warmup.warmup(mock.Mock(), 70., 0., False, prepare,
                           initial_bed_temp=25.)
        self.assertEqual(self.now, 150.)

    def test_adaptive_high_temperature_keeps_existing_hold(self):
        self.warmup = self.adaptive_warmup()
        self.target = 71.
        self.run_warmup(71.)
        self.assertEqual(self.now, 300.)

    def test_adaptive_active_chamber_assist_skips_explicit_bed_hold(self):
        self.warmup = self.adaptive_warmup()
        self.chamber.get_temp.side_effect = (
            lambda now: (25. if now < 8. else 50., 50.))
        self.bed.get_temp.side_effect = (
            lambda now: (105. if now < 8. else self.target, self.target))
        self.run_warmup(90., 50.)
        self.assertEqual(self.now, 8.)

    def test_initial_snapshot_validation(self):
        self.warmup = self.adaptive_warmup()
        command = mock.Mock()
        command.error.side_effect = lambda message: RuntimeError(message)
        for invalid in (float("nan"), float("inf"), -274., 121.):
            with self.subTest(invalid=invalid):
                with self.assertRaisesRegex(RuntimeError, "Invalid initial"):
                    self.warmup.warmup(command, 70., 0., False,
                                       initial_bed_temp=invalid)
        self.bed.set_temp.assert_not_called()

    def test_reports_only_the_current_warmup_phase(self):
        display = self.display_activity()
        seen = []

        def observe(now):
            state = display.get_status(self.now)["message"]
            if not seen or seen[-1] != state:
                seen.append(state)
            return self.advance(now)

        self.reactor.pause.side_effect = observe
        self.bed.get_temp.side_effect = (
            lambda now: (70. if now < 2. else 80., self.target))
        self.run_warmup(80.)
        self.assertEqual(seen[:2], [
            "Heating bed to 80 °C",
            "Heat soaking the bed for 5 minutes",
        ])
        self.assertTrue(all(text.startswith("Heat soaking the bed: ")
                            for text in seen[2:]))
        self.assertIsNone(display.get_status(self.now)["activity"])

    def test_nozzle_updates_display_message_and_restores_gcode_text(self):
        display = self.display_activity()
        display.message = "Slicer message"
        heater = mock.Mock()
        heater.get_name.return_value = "extruder"
        temperature = [200., 0.]
        heater.get_temp.side_effect = lambda now: temperature
        def set_target(target):
            temperature[1] = target

        heater.set_temp.side_effect = set_target
        heaters = PrinterHeaters.__new__(PrinterHeaters)
        heaters.printer = self.printer

        heaters.set_temperature(heater, 240.)
        self.assertEqual(display.get_status(0.)["message"],
                         "Heating nozzle to 240 °C")
        temperature[0] = 240.
        self.assertEqual(display.get_status(1.)["message"], "Slicer message")
        heaters.set_temperature(heater, 215.)
        self.assertEqual(display.get_status(2.)["message"],
                         "Cooling nozzle to 215 °C")
        heaters.set_temperature(heater, 0.)
        self.assertEqual(display.get_status(3.)["message"], "Nozzle heater off")
        self.assertEqual(display.get_status(16.)["message"], "Slicer message")

    def test_nested_command_activity_restores_parent_on_failure(self):
        display = self.display_activity()
        gcode = GCodeDispatch.__new__(GCodeDispatch)
        gcode.printer = self.printer
        gcode.respond_raw = mock.Mock()
        gcode.is_fileinput = False

        def resume(command):
            self.assertEqual(display.get_activity(self.now)["phase"],
                             "resuming_print")
            with self.assertRaises(CommandError):
                gcode.run_script_from_command("M109 S220")
            self.assertEqual(display.get_activity(self.now)["phase"],
                             "resuming_print")

        heaters = PrinterHeaters.__new__(PrinterHeaters)
        heaters.printer = self.printer
        heater = mock.Mock()
        heater.get_name.return_value = "extruder"
        heater.get_temp.return_value = (20., 0.)

        def wait(heater):
            self.assertEqual(display.get_activity(self.now)["phase"],
                             "reheating_to_resume")
            raise CommandError("Failed to reheat")

        heaters._wait_for_temperature = wait

        def heat(command):
            heaters.set_temperature(heater, 220., wait=True)

        gcode.gcode_handlers = {"RESUME": resume, "M109": heat}
        gcode.run_script_from_command("RESUME")
        self.assertIsNone(display.get_activity(self.now))

    def test_soak_starts_when_bed_is_stable(self):
        self.bed.get_temp.side_effect = (
            lambda now: (65. if now < 9. else 70., 70.))
        self.run_warmup(70.)
        self.assertEqual(self.now, 99.)
        self.bed.set_temp.assert_called_once_with(70.)

    def test_soak_message_after_nozzle_preparation(self):
        display = self.display_activity()
        self.reactor.NEVER = float("inf")
        seen = []

        def observe(now):
            seen.append(display.get_status(self.now)["message"])
            return self.advance(now)

        def prepare(finish):
            sample = self.reactor.register_timer.call_args.args[0]
            sample(self.now)
            self.advance(elapsed)
            finish()

        self.reactor.pause.side_effect = observe
        for elapsed, expected in (
                (0., "Heat soaking the bed for 90 seconds"),
                (12., "Heat soaking the bed: 1 min 18 sec remaining"),
                (0.25, "Heat soaking the bed for 90 seconds"),
                (30., "Heat soaking the bed: 1 min 0 sec remaining"),
                (31., "Heat soaking the bed: 59 sec remaining"),
                (89.25, "Heat soaking the bed: 1 sec remaining")):
            with self.subTest(elapsed=elapsed):
                self.advance(0.)
                seen.clear()
                self.warmup.warmup(mock.Mock(), 70., 0., True, prepare)
                self.assertEqual(seen[0], expected)
                self.assertEqual(self.now, 90.)

    def watch_status(self, bed_temp):
        """Return each new display text with its time, and all durations."""
        display = self.display_activity()
        texts, statuses = [], set()

        def observe(now):
            status = display.get_status(self.now)
            statuses.add(tuple(status["activity"].items()))
            if not texts or texts[-1][1] != status["message"]:
                texts.append((self.now, status["message"]))
            return self.advance(now)

        self.reactor.pause.side_effect = observe
        self.warmup_command = self.run_warmup(bed_temp)
        return texts, statuses

    def test_soak_counts_down_once_per_whole_second(self):
        texts, statuses = self.watch_status(70.)
        self.assertEqual(self.now, 90.)
        self.assertEqual(len(texts), 90)
        self.assertEqual(len(statuses), 90)
        self.assertEqual([time for time, _ in texts], list(range(90)))
        self.assertEqual(texts[:2], [
            (0., "Heat soaking the bed for 90 seconds"),
            (1., "Heat soaking the bed: 1 min 29 sec remaining")])
        self.assertEqual(texts[30:32], [
            (30., "Heat soaking the bed: 1 min 0 sec remaining"),
            (31., "Heat soaking the bed: 59 sec remaining")])
        self.assertEqual(texts[-1],
                         (89., "Heat soaking the bed: 1 sec remaining"))
        self.assertEqual(self.soak_console_messages(),
                         ["Heat soaking the bed for 90 seconds"])

    def soak_console_messages(self):
        return [
            call.args[0]
            for call in self.warmup_command.respond_info.call_args_list
            if call.args[0].startswith("Heat soaking the bed")
        ]

    def test_long_soak_formats_minutes_and_seconds(self):
        texts, statuses = self.watch_status(80.)
        self.assertEqual(self.now, 300.)
        self.assertEqual(len(texts), 300)
        self.assertEqual(len(statuses), 300)
        self.assertEqual(texts[:2], [
            (0., "Heat soaking the bed for 5 minutes"),
            (1., "Heat soaking the bed: 4 min 59 sec remaining")])
        self.assertEqual(texts[240:242], [
            (240., "Heat soaking the bed: 1 min 0 sec remaining"),
            (241., "Heat soaking the bed: 59 sec remaining")])
        self.assertEqual(self.soak_console_messages(),
                         ["Heat soaking the bed for 5 minutes"])

    def test_zero_soak_has_no_countdown_or_start_message(self):
        display = self.display_activity()
        self.warmup.soak = 0.
        self.warmup_command = self.run_warmup(70.)
        self.assertEqual(self.now, 0.)
        self.assertIsNone(display.get_activity(self.now))
        self.assertEqual(self.soak_console_messages(), [])

    def test_soak_restarted_by_a_temperature_drop_shows_the_full_time(self):
        self.bed.get_temp.side_effect = (
            lambda now: (60. if 25. <= now < 40. else 70., 70.))
        texts, _ = self.watch_status(70.)
        self.assertEqual(dict(texts)[24.],
                         "Heat soaking the bed: 1 min 6 sec remaining")
        self.assertEqual(dict(texts)[25.], "Heating bed to 70 °C")
        self.assertEqual(dict(texts)[40.],
                         "Heat soaking the bed for 90 seconds")
        self.assertEqual(dict(texts)[41.],
                         "Heat soaking the bed: 1 min 29 sec remaining")
        self.assertEqual(self.soak_console_messages(),
                         ["Heat soaking the bed for 90 seconds"] * 2)
        self.assertEqual(self.now, 130.)

    def test_nozzle_preparation_counts_toward_bed_soak(self):
        command = mock.Mock()
        timer = self.reactor.register_timer.return_value
        self.reactor.NEVER = float("inf")

        def prepare(finish):
            sample = self.reactor.register_timer.call_args.args[0]
            for second in range(61):
                self.advance(float(second))
                sample(self.now)
            finish()
            self.assertEqual(self.now, 90.)

        self.warmup.warmup(command, 70., 0., True, prepare)

        self.reactor.update_timer.assert_called_once_with(
            timer, self.reactor.NEVER)
        self.reactor.unregister_timer.assert_called_once_with(timer)

    def test_background_soak_does_not_reappear_between_nozzle_operations(self):
        from extras.display_status import activity

        display = self.display_activity()
        command = mock.Mock()
        self.reactor.NEVER = float('inf')

        def prepare(finish):
            sample = self.reactor.register_timer.call_args.args[0]
            for phase in ('heating_nozzle', 'cleaning_nozzle'):
                with activity(self.printer, phase):
                    sample(self.now)
                    self.assertEqual(display.get_activity(self.now)['phase'],
                                     phase)
                self.assertIsNone(display.get_activity(self.now))
                self.advance(self.now + 30.)
            finish()

        seen = []
        def observe(now):
            seen.append(display.get_status(self.now)['message'])
            return self.advance(now)

        self.reactor.pause.side_effect = observe
        self.warmup.warmup(command, 70., 0., True, prepare)
        self.assertEqual(list(dict.fromkeys(seen)), [
            'Heat soaking the bed: %d sec remaining' % left
            for left in range(30, 0, -1)])
        self.assertEqual(self.now, 90.)

    def test_completed_background_soak_is_not_announced_as_another_wait(self):
        display = self.display_activity()
        self.reactor.NEVER = float('inf')

        def prepare(finish):
            sample = self.reactor.register_timer.call_args.args[0]
            sample(0.)
            self.advance(100.)
            sample(self.now)
            self.assertIsNone(display.get_activity(self.now))
            finish()

        self.warmup.warmup(mock.Mock(), 70., 0., True, prepare)
        self.reactor.pause.assert_not_called()
        self.assertIsNone(display.get_activity(self.now))

    def test_chamber_assist_starts_before_nozzle_preparation(self):
        command = mock.Mock()
        self.bed.get_temp.side_effect = (
            lambda now: (105. if now < 8. else self.target, self.target))

        def prepare(finish):
            self.toolhead.manual_move.assert_called_once_with(
                [None, None, 175.], 5.)
            self.assertEqual(self.target, 105.)
            self.auxiliary.fan.set_speed_from_command.assert_called_once_with(
                1.)
            self.advance(5.)
            finish()
            self.assertEqual(self.target, 90.)
            self.assertEqual(self.now, 8.)
            self.auxiliary.fan.set_speed_from_command.assert_called_with(0.)

        self.warmup.warmup(command, 90., 50., True, prepare)
        self.reactor.register_timer.assert_not_called()

    def test_finished_background_warmup_still_checks_cancellation(self):
        self.reactor.NEVER = float('inf')
        for chamber in (0., 50.):
            with self.subTest(chamber=chamber):
                def prepare(finish):
                    if not chamber:
                        sample = self.reactor.register_timer.call_args.args[0]
                        sample(0.)
                    self.advance(400.)
                    self.printer.objects[
                        "pause_resume"].cancel_request_pending = True
                    finish()

                with self.assertRaises(PrintCancelled):
                    self.warmup.warmup(mock.Mock(), 70., chamber, True, prepare)
                self.printer.objects[
                    "pause_resume"].cancel_request_pending = False
                self.advance(0.)

    def test_chamber_wait_is_only_visible_when_preparation_waits_for_it(self):
        from extras.display_status import activity

        display = self.display_activity()

        def prepare(finish):
            with activity(self.printer, 'cleaning_nozzle'):
                self.assertEqual(display.get_activity(self.now)['phase'],
                                 'cleaning_nozzle')
            self.assertIsNone(display.get_activity(self.now))
            finish()

        seen = []
        def observe(now):
            seen.append(display.get_status(self.now)['message'])
            return self.advance(now)

        self.reactor.pause.side_effect = observe
        self.warmup.warmup(mock.Mock(), 90., 50., True, prepare)
        self.assertEqual(set(seen), {'Heating chamber with the bed'})

    def test_bed_temperature_drop_restarts_soak(self):
        self.bed.get_temp.side_effect = (
            lambda now: (60. if 30. <= now < 35. else self.target,
                         self.target))
        self.run_warmup(65.)
        self.assertEqual(self.now, 125.)

    def test_pid_busy_inside_temperature_band_does_not_restart_soak(self):
        self.bed.get_temp.side_effect = (
            lambda now: (51.6 if 30. <= now < 60. else 50., 50.))
        self.bed.check_busy.side_effect = (
            lambda now: now < 5. or 30. <= now < 60.)
        self.run_warmup(50.)
        self.assertEqual(self.now, 95.)

    def test_initial_bed_settling_uses_stock_pid_limits(self):
        self.bed.name = "heater_bed"
        self.bed.get_max_power.return_value = 1.
        self.bed.get_smooth_time.return_value = 1.
        config = mock.Mock()
        config.getfloat.side_effect = {
            "pid_Kp": 37., "pid_Ki": .18, "pid_Kd": 280.,
        }.__getitem__
        control = ControlPID(self.bed, config)
        self.bed.get_temp.return_value = (52., 50.)

        def check_busy(now):
            control.prev_temp_deriv = .51 if now < 5. else .5
            return control.check_busy(now, 52., 50.)

        self.bed.check_busy.side_effect = check_busy
        self.run_warmup(50.)
        self.assertEqual(self.now, 95.)

    def test_zero_bed_target_skips_the_timer(self):
        self.run_warmup(0.)
        self.bed.set_temp.assert_called_once_with(0.)
        self.reactor.pause.assert_not_called()

    def test_hot_bed_soaks_five_minutes(self):
        self.run_warmup(71.)
        self.assertEqual(self.now, 300.)

    def test_chamber_assist_then_cools_to_print_target_without_soak(self):
        self.bed.get_temp.side_effect = (
            lambda now: (105. if now < 8. else self.target, self.target))
        self.run_warmup(90., 50.)
        self.assertEqual(self.bed.set_temp.call_args_list,
                         [mock.call(105.), mock.call(90.)])
        self.assertEqual(self.now, 8.)
        self.assertEqual([
            call.args[0] for call in
            self.auxiliary.fan.set_speed_from_command.call_args_list],
            [1., 0.])

    def test_chamber_park_uses_profile_drop_speed(self):
        self.printer.objects["z_align"] = mock.Mock(fast_drop_speed=15.)
        self.toolhead.get_kinematics().max_z_velocity = 10.
        rails = self.toolhead.get_kinematics().rails
        rails[2].get_range.return_value = (0., 300.)
        self.run_warmup(90., 50., park=1)
        self.toolhead.manual_move.assert_called_once_with(
            [None, None, 150.], 10.)

    def test_chamber_assist_parks_homed_bed_at_mid_travel(self):
        self.run_warmup(90., 50., park=1)
        self.toolhead.manual_move.assert_called_once_with(
            [None, None, 175.], 5.)

    def test_chamber_assist_does_not_raise_bed_from_below_midpoint(self):
        self.toolhead.get_position.return_value = [175., 175., 200., 0.]
        self.run_warmup(90., 50., park=1)
        self.toolhead.manual_move.assert_not_called()

    def test_chamber_assist_requires_homed_z_before_motion_or_heat(self):
        self.toolhead.get_status.return_value = {"homed_axes": "xy"}
        with self.assertRaisesRegex(RuntimeError, "Home Z"):
            self.run_warmup(90., 50., park=1)
        self.heaters.turn_off_all_heaters.assert_not_called()
        self.printer.gcode.run_script_from_command.assert_not_called()

    def test_standalone_chamber_wait_uses_side_fan_without_motion(self):
        command = mock.Mock()
        command.get_float.return_value = 50.
        self.warmup.cmd_WAIT_FOR_CHAMBER(command)
        self.toolhead.manual_move.assert_not_called()
        self.assertEqual([
            call.args[0] for call in
            self.auxiliary.fan.set_speed_from_command.call_args_list],
            [1., 0.])

    def test_already_warm_chamber_still_soaks_bed(self):
        self.chamber_ready = 0.
        self.run_warmup(90., 50.)
        self.assertEqual(self.now, 300.)
        self.bed.set_temp.assert_called_once_with(90.)

    def test_chamber_timeout_turns_off_heaters(self):
        self.chamber_ready = 20.
        with self.assertRaisesRegex(RuntimeError, "Chamber did not reach"):
            self.run_warmup(90., 50.)
        self.heaters.turn_off_all_heaters.assert_called_once()
        self.auxiliary.fan.set_speed_from_command.assert_any_call(0.)

    def test_cancel_before_warmup_is_not_lost(self):
        self.printer.command_error = CommandError
        self.printer.objects["pause_resume"].cancel_request_pending = True
        with self.assertRaises(PrintCancelled):
            self.run_warmup(65.)
        self.bed.set_temp.assert_not_called()
        self.heaters.turn_off_all_heaters.assert_called_once()
        # The next manual command can run once cancellation has returned.
        self.printer.objects["pause_resume"].cancel_request_pending = False
        self.run_warmup(65.)
        self.bed.set_temp.assert_called_once_with(65.)

    def test_manual_warmup_does_not_abort_cancel_cleanup(self):
        self.printer.objects["pause_resume"].cancel_request_pending = True
        self.sd.is_dispatching_print_warmup.return_value = False
        self.run_warmup(0.)
        self.heaters.turn_off_all_heaters.assert_not_called()

    def test_cancel_interrupts_soak_and_turns_off_heaters(self):
        def cancel(now):
            self.printer.objects["pause_resume"].cancel_request_pending = True
            return self.advance(now)

        self.reactor.pause.side_effect = cancel
        self.printer.command_error = CommandError
        with self.assertRaisesRegex(PrintCancelled, "Print warmup cancelled"):
            self.run_warmup(65.)
        self.heaters.turn_off_all_heaters.assert_called_once()


if __name__ == "__main__":
    unittest.main()

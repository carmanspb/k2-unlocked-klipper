"""Manual filament lighting through registered commands and the shared API."""
import unittest
from unittest import mock

import test_cfs_pipeline as pipeline
from test_cfs_api import Mutex
from gcode import CommandError, GCodeCommand

LIGHT_ON = "SET_PIN PIN=chamber_led VALUE=1"


class FilamentServiceLightTests(unittest.TestCase):
    def setUp(self):
        pipeline.CFSPipelineTests.setUp(self)
        self.command = pipeline.CFSPipelineTests.configure_hotend(self)
        self.engine = self.box.change_engine
        self.printer.objects["output_pin chamber_led"] = object()
        self.gcode = self.printer.gcode
        self.lit = False
        self.gcode.run_script_from_command.side_effect = self._script

    def _script(self, script):
        if script == LIGHT_ON:
            self.lit = True

    def _dispatch(self, name, **params):
        pipeline.CFSPipelineTests.run_registered(self, name, **params)

    def _external_motion(self):
        self.box.drivers.clear()
        self.box.box_ids.clear()
        self.controller.sensor = True
        motion = mock.Mock()
        engine = self.engine
        engine._start_heat = motion.heat
        engine._move_to_wastebin = motion.park
        engine._wait_for_heat = motion.wait
        engine._relative_extrude = motion.extrude
        engine._cutter_ready = lambda: True
        engine._cut_filament = motion.cut
        engine._wait_for_sensor = motion.sensor
        self.box.service_zone.service_move = motion.move
        self.box.nozzle_clean = motion.wipe
        return motion

    def _assert_lit_before_heat(self, motion):
        motion.heat.side_effect = lambda *args: self.assertTrue(self.lit)

    def test_console_external_load_and_unload_light_before_heat(self):
        motion = self._external_motion()
        self._assert_lit_before_heat(motion)
        self._dispatch("BOX_SELECT_SLOT", SLOT=str(self.box.external_slot))
        self.assertTrue(self.lit)
        self.lit = False  # user may still control the light manually
        self._dispatch("BOX_UNLOAD")
        self.assertTrue(self.lit)
        self.assertEqual(
            self.gcode.run_script_from_command.call_args_list.count(
                mock.call(LIGHT_ON)), 2)
        self.assertNotIn(mock.call("SET_PIN PIN=chamber_led VALUE=0"),
                         self.gcode.run_script_from_command.call_args_list)

    def test_shared_api_external_load_unload(self):
        motion = self._external_motion()
        self._assert_lit_before_heat(motion)
        self.gcode.get_mutex.return_value = Mutex()
        self.gcode.error = CommandError
        self.gcode.create_gcode_command.side_effect = (
            lambda command, line, params: GCodeCommand(
                self.gcode, command, line, params, False))
        api = self.box.api
        for action in ("load", "unload"):
            with self.subTest(action=action):
                self.lit = False
                request = dict(api_version=1,
                               request_id=api.info()["next_request_id"],
                               topology=api.info()["topology"],
                               operation=action, slot="external")
                api.submit(request)
                self.printer.reactor.callbacks.pop()(100.)
                result = api.result(dict(
                    api_version=1,
                    request_id=request["request_id"]))["operation"]
                self.assertEqual(result["state"], "succeeded", result)
                self.assertTrue(self.lit)
        self.assertEqual(
            self.gcode.run_script_from_command.call_args_list.count(
                mock.call(LIGHT_ON)), 2)

    def test_direct_physical_load_turns_light_on_before_operation(self):
        with mock.patch.object(self.box, "physical_load",
                               side_effect=lambda *a:
                               self.assertTrue(self.lit)):
            self._dispatch("BOX_LOAD", SLOT="0")
        self.assertTrue(self.lit)

    def test_pause_capture_turns_light_on_and_missing_pin_is_optional(self):
        self.box.drivers.clear()
        self.box.box_ids.clear()
        self._dispatch("_BOX_PAUSE_CAPTURE")
        self.assertTrue(self.lit)
        self.lit = False
        del self.printer.objects["output_pin chamber_led"]
        self._dispatch("_BOX_PAUSE_CAPTURE")
        self.assertFalse(self.lit)

    def test_light_failure_does_not_interrupt_pause(self):
        self.engine.resume_prepared = True
        self.printer.command_error = CommandError
        self.gcode.run_script_from_command.side_effect = CommandError(
            "pin unavailable")
        with self.assertLogs(level="WARNING"):
            self._dispatch("_BOX_PAUSE_CAPTURE")
        self.assertFalse(self.engine.resume_prepared)

    def test_nonmanual_change_does_not_force_light_on(self):
        self._external_motion()
        self.engine.change(self.command, self.box.external_slot, flush=True)
        self.assertFalse(self.lit)

    def test_automatic_end_print_unload_does_not_force_light_on(self):
        self.controller.path_present = True
        self.controller.sensor = True
        self.box.nozzle_clean = mock.Mock()
        stats = self.printer.objects["print_stats"]
        stats.state, stats.filename = "complete", "finished.gcode"
        self.box.finish_unload_job = (stats.filename, 100.)
        self.box.finish_unload_ready = True
        self.box.store.set_setting("unload_after_print_enabled", True)
        with mock.patch.object(self.engine, "_unload_physical") as unload:
            self._dispatch("CFS_FINISH_PRINT_UNLOAD")
            unload.assert_called_once()
        self.assertFalse(self.lit)

# Copyright (C) 2027 219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Exercise fitted session models and Klipper's actual SAVE_CONFIG staging."""
import configparser
import copy
import importlib.util
import io
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "klippy"), str(ROOT / "lib/cartographer")]
if not all(importlib.util.find_spec(name) for name in
           ("greenlet", "typing_extensions", "numpy")):
    raise unittest.SkipTest("Cartographer runtime dependencies are required")

from configfile import ConfigAutoSave
from cartographer import __version__
from cartographer.adapters.klipper.configuration import KlipperConfiguration
from cartographer.interfaces.printer import Position, Sample
from cartographer.macros.scan_calibrate import ScanCalibrateMacro
from cartographer.probe import ScanMode, ScanModel
from cartographer.probe.scan_mode import ScanModeConfiguration


class Params:
    def __init__(self, **values):
        self.values = values

    def get(self, name, default=None):
        return self.values.get(name, default)


class CartographerReferenceModelTest(unittest.TestCase):
    MODEL_SECTION = "cartographer scan_model default"

    def setUp(self):
        self.autosave = ConfigAutoSave(mock.Mock())
        self.autosave.fileconfig = configparser.RawConfigParser()
        self.autosave.fileconfig.read_dict({self.MODEL_SECTION: {
            "coefficients": "0,1", "domain": "0.000001,0.000002",
            "z_offset": "0.25", "reference_temperature": "25.0",
            "software_version": __version__, "mcu_version": "test-mcu",
        }})
        self.mcu = mock.MagicMock()
        self.mcu.get_mcu_version.return_value = "test-mcu"
        self.toolhead = mock.Mock()
        self.toolhead.get_position.return_value = Position(175, 175, 5)
        self.toolhead.is_homed.return_value = True
        self.toolhead.get_gcode_z_offset.return_value = 0
        self.toolhead.get_axis_limits.return_value = (0, 350)
        self.toolhead.get_last_move_time.return_value = 1

        self.config = KlipperConfiguration.__new__(KlipperConfiguration)
        self.config._config = self.autosave
        self.config._mcu = self.mcu
        self.config.scan_model_prefix = "cartographer scan_model"
        self.config.bed_mesh = SimpleNamespace(zero_reference_position=(175, 175),
                                               horizontal_move_z=5.)
        self.config.general = SimpleNamespace(x_offset=0, y_offset=-21,
                                              travel_speed=120., lift_speed=5.)
        self.saved = self.config.prepare_scan_model(
            ScanModel.fit("default", self.samples(0.25), z_offset=0))
        self.config.scan = SimpleNamespace(models={"default": self.saved})
        self.scan = ScanMode(
            self.mcu, self.toolhead,
            ScanModeConfiguration(x_offset=0, y_offset=-21, probe_speed=5,
                                  samples=10, models=self.config.scan.models),
            None, None)
        self.scan.load_model("default")
        self.probe = SimpleNamespace(scan=self.scan,
                                     perform_touch=mock.Mock(return_value=0.1))
        self.macro = ScanCalibrateMacro(self.probe, self.toolhead, self.config)
        self.session = self.mcu.start_session.return_value.__enter__.return_value
        self.session.items = self.samples(0.)
        self.session.get_items.return_value = self.session.items

    @staticmethod
    def samples(shift):
        return [Sample(frequency=1. / (1e-6 + (0.1 + i * .04) * 1e-7),
                       time=i / 100.,
                       position=Position(175, 196, 0.1 + i * .04 + shift),
                       temperature=25., raw_count=30000000)
                for i in range(136)]

    def snapshot(self):
        data = io.StringIO()
        self.autosave.fileconfig.write(data)
        return (data.getvalue(), copy.deepcopy(self.autosave.get_status(0)))

    def run_reference(self, method):
        self.macro.run(Params(METHOD=method))

    def test_runtime_only_uses_fitted_model_without_staging(self):
        original = self.snapshot()
        sample = self.samples(0.)[50]
        self.assertAlmostEqual(self.scan.calculate_sample_distance(sample),
                               sample.position.z + 0.25, places=5)
        self.run_reference("reference_runtime")
        self.assertEqual(self.snapshot(), original)
        self.assertIs(self.config.scan.models["default"], self.saved)
        self.assertAlmostEqual(self.scan.calculate_sample_distance(sample),
                               sample.position.z, places=5)
        self.assertEqual(self.scan.get_model().config.version_info,
                         self.saved.version_info)
        self.scan.load_model("default")
        self.assertIs(self.scan.get_model().config, self.saved)

    def test_repeated_runtime_keeps_existing_pending_settings(self):
        self.autosave.set("extruder", "pid_kp", "14.2")
        self.run_reference("reference")
        staged_model = self.config.scan.models["default"]
        self.assertTrue(self.autosave.save_config_pending)
        original = self.snapshot()
        for shift in (0.1, 0.2):
            self.session.get_items.return_value = self.samples(shift)
            self.run_reference("reference_runtime")
            sample = self.samples(0.)[50]
            self.assertAlmostEqual(self.scan.calculate_sample_distance(sample),
                                   sample.position.z + shift, places=5)
            self.assertEqual(self.snapshot(), original)
            self.assertIs(self.config.scan.models["default"], staged_model)

    def test_commissioning_stages_all_model_fields_and_loads_model(self):
        self.run_reference("reference")
        staged = self.autosave.get_status(0)["save_config_pending_items"]
        self.assertEqual(set(staged[self.MODEL_SECTION]), {
            "coefficients", "domain", "z_offset", "reference_temperature",
            "software_version", "mcu_version"})
        self.assertTrue(self.autosave.save_config_pending)
        self.assertIs(self.scan.get_model().config,
                      self.config.scan.models["default"])
        self.assertIsNot(self.scan.get_model().config, self.saved)

    def test_explicit_manual_and_touch_calibration_still_stage_model(self):
        for method in ("manual", "touch"):
            with self.subTest(method=method):
                self.setUp()
                self.toolhead.manual_probe.side_effect = (
                    lambda callback: callback(Position(175, 175, 5)))
                self.run_reference(method)
                self.assertTrue(self.autosave.save_config_pending)
                self.assertIs(self.scan.get_model().config,
                              self.config.scan.models["default"])

    def test_runtime_can_load_without_a_previously_saved_model(self):
        self.config.scan.models.clear()
        self.autosave.fileconfig.remove_section(self.MODEL_SECTION)
        self.scan = ScanMode(
            self.mcu, self.toolhead,
            ScanModeConfiguration(x_offset=0, y_offset=-21, probe_speed=5,
                                  samples=10, models=self.config.scan.models),
            None, None)
        self.probe.scan = self.scan
        original = self.snapshot()
        self.assertFalse(self.scan.has_model())
        self.run_reference("reference_runtime")
        self.assertTrue(self.scan.has_model())
        sample = self.samples(0.)[50]
        self.assertAlmostEqual(self.scan.calculate_sample_distance(sample),
                               sample.position.z, places=5)
        self.assertEqual(self.config.scan.models, {})
        self.assertEqual(self.snapshot(), original)

    def test_failed_runtime_leaves_active_and_staged_models_unchanged(self):
        self.autosave.set("extruder", "pid_kp", "14.2")
        original = self.snapshot()
        active = self.scan.get_model()
        self.session.get_items.return_value = [
            Sample(1., 0., None, 25., 0)]
        with self.assertRaisesRegex(RuntimeError, "Not all samples are valid"):
            self.run_reference("reference_runtime")
        self.assertIs(self.scan.get_model(), active)
        self.assertEqual(self.snapshot(), original)
        self.session.get_items.return_value = self.samples(0.)
        self.mcu.get_mcu_version.return_value = None
        with self.assertRaisesRegex(RuntimeError, "MCU is not connected"):
            self.run_reference("reference_runtime")
        self.assertIs(self.scan.get_model(), active)
        self.assertIs(self.config.scan.models["default"], self.saved)
        self.assertEqual(self.snapshot(), original)

    def test_invalid_method_is_rejected_before_motion(self):
        with self.assertRaisesRegex(RuntimeError, "Invalid choice"):
            self.run_reference("unknown")
        self.toolhead.move.assert_not_called()
        self.mcu.check_coil.assert_not_called()

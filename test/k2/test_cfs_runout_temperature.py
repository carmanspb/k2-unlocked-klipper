# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "klippy"))
from extras.box_change import BoxChangeEngine


class RunoutTemperatureTests(unittest.TestCase):
    def setUp(self):
        self.engine = BoxChangeEngine.__new__(BoxChangeEngine)
        heater = SimpleNamespace(min_extrude_temp=170.0)
        extruder = SimpleNamespace(get_heater=lambda: heater)
        self.engine.printer = SimpleNamespace(
            lookup_object=lambda name: extruder)
        self.engine._purge_temperature = Mock(return_value=240)
        self.request = SimpleNamespace(
            source=0, target=1, pre_box_target=205.4)

    def test_saved_print_target_is_used_for_same_filament_runout(self):
        self.assertEqual(self.engine._runout_temperature(self.request), 205)
        self.engine._purge_temperature.assert_not_called()

    def test_cold_or_missing_print_target_uses_safe_purge_temperature(self):
        for target in (None, 0, 160, 170, 172):
            self.request.pre_box_target = target
            self.assertEqual(self.engine._runout_temperature(self.request), 240)


if __name__ == "__main__":
    unittest.main()

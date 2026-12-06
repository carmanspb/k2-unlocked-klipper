# Native step-compression direction regression.
# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]


class StepperDirectionTest(unittest.TestCase):
    def test_direction_matches_commands_and_homing_reset(self):
        with tempfile.TemporaryDirectory(prefix="k2-stepper-") as directory:
            executable = str(Path(directory) / "direction-test")
            subprocess.run([
                "cc", "-I" + str(ROOT / "klippy/chelper"),
                "-I" + str(ROOT / "src"),
                str(ROOT / "test/k2/stepper_direction.c"), "-lm",
                "-o", executable], check=True, capture_output=True)
            subprocess.run([executable], check=True, capture_output=True)

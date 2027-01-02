# Copyright (C) 2026 219259732+carmanspb@users.noreply.github.com
# SPDX-License-Identifier: GPL-3.0-only
# Source: https://github.com/carmanspb/k2-unlocked-klipper
"""Check the packaged OpenRC launcher and existing affinity overrides."""
import os
from pathlib import Path
import subprocess
import unittest


SERVICE = Path(__file__).resolve().parents[2] / "packaging/k2-klipper.init"


class OpenRCSchedulingTest(unittest.TestCase):
    def launcher(self, cpu=None):
        env = dict(os.environ)
        env.pop("klipper_cpu", None)
        if cpu is not None:
            env["klipper_cpu"] = cpu
        script = ('. "$1"; printf "%s\\n" "$command" "$command_args" '
                  '"$supervise_daemon_args"')
        result = subprocess.run(
            ["sh", "-c", script, "service-test", str(SERVICE)],
            env=env, check=True,
            capture_output=True, text=True)
        return result.stdout.splitlines()

    def test_requires_hardware_bus_before_klipper_starts(self):
        result = subprocess.run(
            ["sh", "-c", '. "$1"; need() { printf "%s\\n" "$@"; }; depend',
             "service-test", str(SERVICE)], check=True,
            capture_output=True, text=True)
        self.assertEqual(result.stdout.splitlines(),
                         ["k2-application-settings", "k2-hardware-bus"])

    def test_default_launches_python_without_a_cpu_restriction(self):
        command, args, supervisor = self.launcher()
        self.assertEqual(
            command, "/usr/lib/k2-unlocked/venvs/klipper/bin/python")
        self.assertTrue(args.startswith(
            "/usr/lib/k2-unlocked/klipper/klippy/klippy.py "))
        self.assertEqual(supervisor, "--nicelevel -5")

    def test_existing_cpu_override_still_uses_taskset(self):
        command, args, _ = self.launcher("1")
        self.assertEqual(command, "/usr/bin/taskset")
        self.assertTrue(args.startswith(
            "-c 1 /usr/lib/k2-unlocked/venvs/klipper/bin/python "))

    def test_empty_override_restores_unrestricted_launcher(self):
        self.assertEqual(self.launcher(""), self.launcher())

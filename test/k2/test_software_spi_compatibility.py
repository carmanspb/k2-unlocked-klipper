# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras import bus


class SoftwareSPICompatibilityTests(unittest.TestCase):
    def test_both_software_spi_command_variants(self):
        for modern in (False, True):
            with self.subTest(modern=modern):
                mcu = mock.Mock()
                mcu.create_oid.return_value = 4
                mcu.try_lookup_command.return_value = modern
                mcu.seconds_to_clock.return_value = 24
                spi = bus.MCU_SPI(mcu, None, 'PA4', 0, 5000000,
                                  sw_pins=('PA6', 'PA7', 'PA5'))
                spi.build_config()
                command = ('spi_set_sw_bus' if modern
                           else 'spi_set_software_bus')
                speed = 'pulse_ticks=24' if modern else 'rate=5000000'
                mcu.add_config_cmd.assert_called_with(
                    '%s oid=4 miso_pin=PA6 mosi_pin=PA7 sclk_pin=PA5 mode=0 %s'
                    % (command, speed))
                mcu.get_printer.assert_not_called()

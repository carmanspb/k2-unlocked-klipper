# Copyright (C) 2026 219259732+carmanspb@users.noreply.github.com
# SPDX-License-Identifier: GPL-3.0-only
# Source: https://github.com/carmanspb/k2-unlocked-klipper
"""Check SAVE_CONFIG backup retention without printer hardware."""
import configparser
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'klippy'))
from configfile import ConfigAutoSave, PrinterConfig, prune_printer_config_backups


class ConfigBackupRetentionTest(unittest.TestCase):
    def test_printer_setting_controls_retention(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'printer.cfg'
            config.write_text('[printer]\nconfig_backup_count: 1\n')
            printer = mock.Mock()
            printer.get_start_args.return_value = {'config_file': str(config)}
            manager = PrinterConfig(printer)
            manager.read_main_config()
            self.assertEqual(manager.autosave.backup_count, 1)

            config.write_text('[printer]\nconfig_backup_count: 0\n')
            with self.assertRaises(configparser.Error):
                PrinterConfig(printer).read_main_config()

    def test_keeps_configured_number_and_unrelated_files(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'printer.cfg'
            config.write_text('current')
            names = [f'printer-2026120{day}_120000.cfg' for day in range(1, 5)]
            for name in names:
                (config.parent / name).write_text(name)
            (config.parent / 'printer-overrides.cfg').write_text('override')
            (config.parent / 'printer-20261204_bad.cfg').write_text('other')
            link = config.parent / 'printer-20261200_120000.cfg'
            link.symlink_to(config)

            prune_printer_config_backups(str(config), 2)

            self.assertEqual(sorted(path.name for path in config.parent.glob('printer-*.cfg')),
                             ['printer-20261200_120000.cfg', names[2], names[3],
                              'printer-20261204_bad.cfg', 'printer-overrides.cfg'])
            self.assertEqual(config.read_text(), 'current')
            self.assertTrue(link.is_symlink())

    def test_save_without_restart_uses_retention_setting(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'printer.cfg'
            config.write_text('[box]\ncut_pos_x: -5\n')
            for day in range(1, 4):
                (config.parent / f'printer-2026120{day}_120000.cfg').write_text('old')
            printer = mock.Mock()
            printer.get_start_args.return_value = {'config_file': str(config)}
            autosave = ConfigAutoSave(printer)
            autosave.backup_count = 1
            autosave.fileconfig = configparser.RawConfigParser()
            autosave.set('box', 'cut_pos_x', '-6.0000')
            gcmd = mock.Mock()
            gcmd.get_int.return_value = 0

            autosave.cmd_SAVE_CONFIG(gcmd)

            backups = sorted(config.parent.glob('printer-*.cfg'))
            self.assertEqual(len(backups), 1)
            self.assertIn('cut_pos_x = -6.0000', config.read_text())
            printer.lookup_object.return_value.request_restart.assert_not_called()

    def test_custom_config_is_not_pruned(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'custom.cfg'
            backup = Path(directory) / 'printer-20261201_120000.cfg'
            backup.write_text('keep')
            prune_printer_config_backups(str(config), 1)
            self.assertTrue(backup.exists())


if __name__ == '__main__':
    unittest.main()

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
from configfile import (ConfigAutoSave, ConfigWrapper,
                        prune_printer_config_backups)
from extras import save_config


class ConfigBackupRetentionTest(unittest.TestCase):
    def test_save_config_section_controls_retention(self):
        parser = configparser.RawConfigParser()
        parser.add_section('save_config')
        parser.set('save_config', 'backup_count', '1')
        printer = mock.Mock()
        autosave = printer.lookup_object.return_value.autosave
        config = ConfigWrapper(printer, parser, {}, 'save_config')
        self.assertIs(save_config.load_config(config), autosave)
        self.assertEqual(autosave.backup_count, 1)

        parser.set('save_config', 'backup_count', '0')
        with self.assertRaises(configparser.Error):
            save_config.load_config(config)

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

            prune_printer_config_backups(str(config), 2,
                                          str(config.parent / names[3]))

            remaining = sorted(path.name for path in
                               config.parent.glob('printer-*.cfg'))
            self.assertEqual(remaining,
                             ['printer-20261200_120000.cfg', names[2],
                              names[3], 'printer-20261204_bad.cfg',
                              'printer-overrides.cfg'])
            self.assertEqual(config.read_text(), 'current')
            self.assertTrue(link.is_symlink())

    def test_save_without_restart_uses_retention_setting(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'printer.cfg'
            config.write_text('[box]\ncut_pos_x: -5\n')
            for day in range(1, 4):
                backup = config.parent / f'printer-2026120{day}_120000.cfg'
                backup.write_text('old')
            printer = mock.Mock()
            printer.get_start_args.return_value = {'config_file': str(config)}
            autosave = ConfigAutoSave(printer)
            autosave.backup_count = 1
            autosave.fileconfig = configparser.RawConfigParser()
            autosave.set('box', 'cut_pos_x', '-6.0000')
            gcmd = mock.Mock()
            gcmd.get_int.return_value = 0

            with mock.patch('configfile.time.strftime',
                            return_value='-20261201_110000'):
                autosave.cmd_SAVE_CONFIG(gcmd)

            backups = sorted(config.parent.glob('printer-*.cfg'))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].name,
                             'printer-20261201_110000.cfg')
            self.assertIn('cut_pos_x = -6.0000', config.read_text())
            request_restart = printer.lookup_object.return_value.request_restart
            request_restart.assert_not_called()

    def test_shared_backups_keep_only_native_configs_within_limit(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'printer.cfg'
            config.write_text('[box]\ncut_pos_x: -5\n')
            backups = config.parent / 'backups'
            backups.mkdir()
            legacy = config.parent / 'printer-20261201_120000.cfg'
            legacy.write_text('legacy')
            older = backups / 'printer-20261202_120000.cfg'
            older.write_text('previous')
            archive = backups / 'config-firmware-20261201.tar.gz'
            archive.write_text('archive')
            moonraker = backups / '.moonraker.conf.bkp'
            moonraker.write_text('moonraker')
            printer = mock.Mock()
            printer.get_start_args.return_value = {'config_file': str(config)}
            autosave = ConfigAutoSave(printer)
            autosave.fileconfig = configparser.RawConfigParser()
            autosave.set('box', 'cut_pos_x', '-6.0000')
            gcmd = mock.Mock()
            gcmd.get_int.return_value = 0

            with mock.patch('configfile.time.strftime',
                            return_value='-20261203_120000'):
                autosave.cmd_SAVE_CONFIG(gcmd)

            self.assertFalse(legacy.exists())
            self.assertEqual(older.read_text(), 'previous')
            current_backup = backups / 'printer-20261203_120000.cfg'
            self.assertEqual(current_backup.read_text(),
                             '[box]\ncut_pos_x: -5\n')
            self.assertEqual(archive.read_text(), 'archive')
            self.assertEqual(moonraker.read_text(), 'moonraker')
            self.assertIn('cut_pos_x = -6.0000', config.read_text())

    def test_custom_config_is_not_pruned(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'custom.cfg'
            backup = Path(directory) / 'printer-20261201_120000.cfg'
            backup.write_text('keep')
            prune_printer_config_backups(str(config), 1, str(backup))
            self.assertTrue(backup.exists())


if __name__ == '__main__':
    unittest.main()

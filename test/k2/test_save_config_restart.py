# SAVE_CONFIG restart option regression tests.
import configparser
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'klippy'))
from configfile import ConfigAutoSave


class SaveConfigRestartTest(unittest.TestCase):
    def test_restart_option(self):
        for restart in (0, 1):
            with self.subTest(restart=restart):
                self.check_save_config(restart)

    def check_save_config(self, restart):
        with tempfile.TemporaryDirectory() as tmp:
            config_path = Path(tmp) / 'printer.cfg'
            config_path.write_text('[box]\ncut_pos_x: -5\n')
            gcode = mock.Mock()
            printer = mock.Mock()
            printer.lookup_object.return_value = gcode
            printer.get_start_args.return_value = {
                'config_file': str(config_path)}
            autosave = ConfigAutoSave(printer)
            autosave.fileconfig = configparser.RawConfigParser()
            autosave.set('box', 'cut_pos_x', '-6.0000')
            gcmd = mock.Mock()
            gcmd.get_int.return_value = restart

            autosave.cmd_SAVE_CONFIG(gcmd)

            gcmd.get_int.assert_called_once_with(
                'RESTART', 1, minval=0, maxval=1)
            self.assertIn('cut_pos_x = -6.0000', config_path.read_text())
            if restart:
                gcode.request_restart.assert_called_once_with('restart')
            else:
                gcode.request_restart.assert_not_called()
                self.assertFalse(autosave.save_config_pending)
                self.assertEqual({}, autosave.status_save_pending)
                self.assertTrue(autosave.fileconfig.has_option(
                    'box', 'cut_pos_x'))


if __name__ == '__main__':
    unittest.main()

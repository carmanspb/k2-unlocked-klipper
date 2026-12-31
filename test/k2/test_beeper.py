import tempfile
import unittest
from pathlib import Path
from unittest import mock

from test_managed_homing import EventPrinter
from extras import beeper


class BeeperTests(unittest.TestCase):
    def setUp(self):
        self.printer = EventPrinter()
        self.reactor = self.printer.reactor
        config = mock.Mock()
        config.get_printer.return_value = self.printer
        config.getboolean.side_effect = lambda name, default: default
        self.beeper = beeper.load_config(config)

    def tick(self):
        timer = self.beeper.timer
        wake = self.reactor.timers[timer]
        self.assertNotEqual(wake, self.reactor.NEVER)
        self.reactor.now = max(self.reactor.now, wake)
        self.reactor.timers[timer] = timer(self.reactor.now)

    def test_disabled_beeper_does_not_subscribe(self):
        config = mock.Mock()
        config.get_printer.return_value = self.printer
        config.getboolean.return_value = False
        listeners = len(self.printer.events["external_rfid_reader:applied"])
        beeper.load_config(config)
        self.assertEqual(
            len(self.printer.events["external_rfid_reader:applied"]), listeners)

    @mock.patch.object(beeper.os, "close")
    @mock.patch.object(beeper.os, "write")
    @mock.patch.object(beeper, "_open_beeper", return_value=42)
    def test_applied_event_runs_one_nonblocking_native_pulse(
            self, open_device, write, close):
        write.side_effect = lambda fd, packet: len(packet)
        self.printer.send_event("external_rfid_reader:applied")
        self.printer.send_event("external_rfid_reader:applied")
        open_device.assert_not_called()
        self.tick()
        self.assertAlmostEqual(self.reactor.timers[self.beeper.timer],
                               self.reactor.now + beeper.BELL_DURATION)
        self.printer.send_event("external_rfid_reader:applied")
        self.tick()
        self.assertEqual(self.reactor.timers[self.beeper.timer],
                         self.reactor.NEVER)
        self.assertEqual([beeper.INPUT_EVENT.unpack(c.args[1])
                          for c in write.call_args_list],
                         [(0, 0, beeper.EV_SND, beeper.SND_BELL, 1),
                          (0, 0, beeper.EV_SND, beeper.SND_BELL, 0)])
        open_device.assert_called_once()
        close.assert_called_once_with(42)

    @mock.patch.object(beeper.os, "close")
    @mock.patch.object(beeper.os, "write")
    @mock.patch.object(beeper, "_open_beeper", return_value=42)
    def test_disconnect_stops_bell_and_cancels_pending(
            self, open_device, write, close):
        write.side_effect = lambda fd, packet: len(packet)
        self.printer.send_event("external_rfid_reader:applied")
        self.tick()
        self.printer.send_event("klippy:disconnect")
        self.assertEqual(beeper.INPUT_EVENT.unpack(write.call_args.args[1])[-1],
                         0)
        close.assert_called_once_with(42)
        self.printer.send_event("external_rfid_reader:applied")
        self.printer.send_event("klippy:shutdown")
        self.assertEqual(self.reactor.timers[self.beeper.timer],
                         self.reactor.NEVER)
        open_device.assert_called_once()

    @mock.patch.object(beeper.os, "close")
    @mock.patch.object(beeper.os, "write")
    @mock.patch.object(beeper, "_open_beeper", return_value=42)
    def test_failed_write_still_stops_and_closes(self, open_device, write,
                                                  close):
        write.side_effect = [0, OSError("gone")]
        self.printer.send_event("external_rfid_reader:applied")
        self.tick()
        self.assertEqual(write.call_count, 2)
        self.assertEqual(beeper.INPUT_EVENT.unpack(write.call_args.args[1])[-1],
                         0)
        close.assert_called_once_with(42)
        self.assertIsNone(self.beeper.fd)

    @mock.patch.object(beeper, "_open_beeper", return_value=None)
    def test_missing_native_buzzer_is_silent(self, open_device):
        self.printer.send_event("external_rfid_reader:applied")
        self.tick()
        self.assertEqual(self.reactor.timers[self.beeper.timer],
                         self.reactor.NEVER)
        self.assertIsNone(self.beeper.fd)


class BeeperDiscoveryTests(unittest.TestCase):
    def test_discovery_checks_driver_and_opened_input_capability(self):
        for sound_event, touch_event, driver, input_name in (
                ("event0", "event1", "pwm-beeper", b"pwm-beeper"),
                ("event1", "event0", "gpio-beeper", b"beeper")):
            with self.subTest(sound_event=sound_event), \
                    tempfile.TemporaryDirectory() as directory:
                sys_input = Path(directory) / "input"
                drivers = Path(directory) / "drivers"
                for event, name in ((sound_event, driver),
                                    (touch_event, "Goodix-TS")):
                    parent = sys_input / event / "device/device"
                    parent.mkdir(parents=True)
                    target = drivers / name
                    target.mkdir(parents=True)
                    (parent / "driver").symlink_to(target)
                with mock.patch.object(beeper.os, "open", return_value=10) \
                        as open_fd, mock.patch.object(
                            beeper.os, "close") as close_fd, mock.patch.object(
                            beeper, "_read_input_info") as ioctl:
                    ioctl.side_effect = [input_name, bytes([2])]
                    self.assertEqual(beeper._open_beeper(
                        sys_input, Path("/unused")), 10)
                    self.assertEqual(open_fd.call_args.args[0].name,
                                     sound_event)
                    close_fd.assert_not_called()
                    ioctl.side_effect = [input_name, bytes([0])]
                    self.assertIsNone(beeper._open_beeper(
                        sys_input, Path("/unused")))
                    close_fd.assert_called_once_with(10)

import unittest
from unittest import mock

import test_cfs_lifecycle as lifecycle
from extras import external_rfid_reader
from extras.serial_485 import build_485_body, build_485_frame


TAP_RECORD = (
    b"10126" b"TEST" b"01" b"000001" b"#112233" b"0001" b"000001"
    + b"\x00" * 6
)


class ExternalRfidReaderTests(unittest.TestCase):
    def setUp(self):
        lifecycle.CFSLifecycleTests.setUp(self)
        self.printer.objects["filament_switch_sensor filament_sensor"] = (
            mock.Mock())
        self.config = mock.Mock()
        self.config.get_printer.return_value = self.printer
        self.config.get.side_effect = lambda name, default: default
        self.config.getboolean.side_effect = lambda name, default: default
        self.reader = external_rfid_reader.load_config(self.config)
        args = self.printer.objects["buttons"].register_buttons.call_args.args
        self.assertEqual(args[0], ["!PA5"])
        self.notify = args[1]
        self.send = self.printer.objects[
            "serial_485 serial485"].cmd_send_data_with_response
        self.send.side_effect = None
        self.send.return_value = build_485_frame(0x11, 0x02, TAP_RECORD)
        self.printer.send_event("serial_485:ready")

    def test_tap_updates_external_spool_without_cfs(self):
        self.notify(0.0, 0)
        self.send.assert_not_called()
        self.notify(1.0, 1)
        self.send.assert_called_once_with(
            build_485_body(0x11, 0x02, header_byte=0xFF),
            timeout=0.5, attempts=2)
        profile = self.box.profile(self.box.external_slot)
        self.assertEqual(profile["material"], "PLA")
        self.assertEqual(profile["color"], "#112233")
        self.assertTrue(profile["rfid_identified"])
        slots = self.box.get_status(0.)["slots"]
        slot = next(s for s in slots if s["external"])
        self.assertTrue(slot["rfid_identified"])
        self.assertFalse(slot["loaded"])

    def test_override_can_change_the_pin_or_disable_the_reader(self):
        buttons = self.printer.objects["buttons"].register_buttons
        self.config.get.side_effect = None
        self.config.get.return_value = "!PC1"
        external_rfid_reader.load_config(self.config)
        self.assertEqual(buttons.call_args.args[0], ["!PC1"])
        buttons.reset_mock()
        self.config.getboolean.side_effect = None
        self.config.getboolean.return_value = False
        external_rfid_reader.load_config(self.config)
        buttons.assert_not_called()

    def test_failed_reads_keep_external_profile(self):
        self.notify(0.0, 1)
        previous = self.box.profile(self.box.external_slot)
        unreadable = (
            None,
            build_485_frame(0x11, 0x02, b"unknown"),
            build_485_frame(0x11, 0x02, b"incomplete"),
            build_485_frame(0x11, 0x02, b"\xff" * 40),
            build_485_frame(0x11, 0x02, b"\x00" * 40),
            build_485_frame(0x11, 0x02, TAP_RECORD, header_byte=1),
            self.send.return_value[:-1]
            + bytes([self.send.return_value[-1] ^ 1]),
        )
        with (mock.patch.object(self.box.store, "save") as save,
              self.assertLogs(level="WARNING")):
            for response in unreadable:
                with self.subTest(response=response):
                    self.send.return_value = response
                    self.notify(1.0, 1)
                    save.assert_not_called()
                    self.assertEqual(
                        self.box.profile(self.box.external_slot), previous)

    def test_scan_does_not_replace_the_spool_reserved_for_a_print(self):
        self.box.drivers[1] = mock.Mock()
        slot = self.box.external_slot
        with mock.patch.object(self.box, "_print_locked_slots",
                               return_value=[slot]):
            self.notify(1.0, 1)
        self.assertFalse(self.box.profile(slot)["material"])

        with mock.patch.object(self.box, "_print_locked_slots",
                               return_value=[0]):
            self.notify(2.0, 1)
        self.assertEqual(self.box.profile(slot)["material"], "PLA")

    def test_inflight_response_is_discarded_after_reconnect(self):
        original = self.box.profile(self.box.external_slot)

        def reconnect(*args, **kwargs):
            self.printer.send_event("serial_485:disconnect", "test")
            self.printer.send_event("serial_485:ready")
            self.notify(1.0, 1)
            return self.send.return_value

        self.send.side_effect = reconnect
        self.notify(0.0, 1)
        self.send.assert_called_once()
        self.assertEqual(self.box.profile(self.box.external_slot), original)

        self.send.side_effect = None
        self.notify(2.0, 1)
        self.assertEqual(
            self.box.profile(self.box.external_slot)["material"], "PLA")

    def test_manual_read_uses_registered_command(self):
        commands = self.printer.gcode.register_command.call_args_list
        command = next(call.args[1] for call in commands
                       if call.args[0] == "RFID_READER_READ")
        gcmd = mock.Mock()
        command(gcmd)
        gcmd.respond_info.assert_called_once_with(
            "Side RFID reader: tag record received")
        self.assertEqual(
            self.box.profile(self.box.external_slot)["material"], "PLA")

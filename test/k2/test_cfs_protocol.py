# CFS protocol regressions; frames and identities are synthetic.
# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
from pathlib import Path
import struct
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'klippy'))
from extras import box_protocol as protocol
from extras.serial_485 import build_485_frame


class CFSProtocolTests(unittest.TestCase):
    def test_load_stages_reject_wrong_payload_shapes(self):
        for stage in protocol.LOAD_STAGE_STATUSES:
            valid = protocol.LOAD_STAGE_PAYLOAD_LENGTHS[stage][0]
            frame = build_485_frame(1, protocol.CMD_LOAD,
                                    bytes(valid + 1), header_byte=0)
            with self.assertRaises(protocol.ProtocolError):
                protocol.decode_stage_reply(frame, 1, stage)

    def test_crc_address_and_command_are_checked(self):
        frame = build_485_frame(1, protocol.CMD_LOAD, b'\x00', header_byte=0)
        protocol.decode_stage_reply(frame, 1, 0)
        for bad in (frame[:-1] + bytes((frame[-1] ^ 0x80,)),
                    build_485_frame(2, protocol.CMD_LOAD, b'\x00',
                                    header_byte=0),
                    build_485_frame(1, protocol.CMD_UNLOAD, b'\x00',
                                    header_byte=0)):
            with self.assertRaises(protocol.ProtocolError):
                protocol.decode_stage_reply(bad, 1, 0)

    def test_driver_encodes_slot_and_never_retries_stage_writes(self):
        transport = mock.Mock()
        transport.cmd_send_data_with_response.return_value = build_485_frame(
            1, protocol.CMD_LOAD, b'', header_byte=0)
        driver = protocol.BoxDriver(transport, 1)
        driver.load_stage(2, 7)
        transport.cmd_send_data_with_response.assert_called_once()
        packet = transport.cmd_send_data_with_response.call_args.args[0]
        self.assertEqual(bytes(packet)[4:], bytes((4, 7, 3)))
        with self.assertRaises(ValueError):
            driver.load_stage(2, 3)
        self.assertEqual(transport.cmd_send_data_with_response.call_count, 1)

    def test_nonfinite_odometer_is_not_motion_evidence(self):
        for value in (float('nan'), float('inf')):
            frame = build_485_frame(1, protocol.CMD_LOAD,
                                    struct.pack('>f', value), header_byte=0)
            reply = protocol.decode_stage_reply(frame, 1, 5)
            self.assertIsNone(protocol.stage_odometer(reply))

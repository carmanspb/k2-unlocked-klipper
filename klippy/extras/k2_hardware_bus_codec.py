# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2027 Simon P. <219259732+carmanspb@users.noreply.github.com>
# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
#
# This file may be distributed under the terms of the GNU General Public
# License version 3 or later.
#
# Part of K2 Unlocked Hardware Bus client.
# Source: https://github.com/carmanspb/k2-unlocked-klipper
#
# Compatibility frame helpers retained from K2 Unlocked Klipper
# 85761ed3d (klippy/extras/serial_485.py), originally ported from
# Jacob10383/kalico ae3c05e7449bfa6343ae26e9a7fe59dafed14350
# (klippy/extras/serial_485.py), modified for K2 Unlocked on 2026-11-27.
"""Compatibility frame helpers; no physical transport or process state."""

PACK_HEAD = 0xF7
PACK_LEN_MIN = 3
PACK_LEN_MAX = 255
CFS_DISCOVERY_ADDR = 0xFE
CFS_DISCOVERY_FUNC = 0xA1
CFS_DISCOVERY_WINDOW = 2.0

def crc8(data):
    # Matches Klipper's msgblock_485_crc8() helper.
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def _byte_value(name, value):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError("serial485 %s must be an integer 0..255" % (name,))
    if value < 0 or value > 0xFF:
        raise ValueError("serial485 %s must be an integer 0..255" % (name,))
    return value


def _payload_bytes(payload):
    if isinstance(payload, int):
        raise TypeError(
            "serial485 payload must be bytes-like or iterable of byte values")
    try:
        return bytes(payload)
    except ValueError:
        raise ValueError("serial485 payload bytes must be 0..255")


def build_485_body(addr, func, payload=b"", header_byte=0x00):
    payload = _payload_bytes(payload)
    declared_len = len(payload) + PACK_LEN_MIN
    if declared_len > PACK_LEN_MAX:
        raise ValueError("serial485 request payload too long")
    return bytes([
        _byte_value("addr", addr),
        declared_len,
        _byte_value("header_byte", header_byte),
        _byte_value("func", func),
    ]) + payload


def check_485_frame_crc(frame):
    frame = bytes(frame)
    if (len(frame) < 6 or frame[0] != PACK_HEAD
            or frame[2] < PACK_LEN_MIN or len(frame) != frame[2] + 3):
        return False, None, None
    expected = crc8(frame[2:-1])
    actual = frame[-1]
    return expected == actual, expected, actual


def get_address_desc(addr):
    if 0x01 <= addr <= 0x04:
        return "CFS Box %d" % addr
    elif addr == 0x21:
        return "MDLX (X-Belt)"
    elif addr == 0x22:
        return "MDLY (Y-Belt)"
    elif addr == 0x81:
        return "Motor Y"
    elif addr == 0x82:
        return "Motor X"
    elif addr == 0x83:
        return "Motor Z"
    elif addr == 0x84:
        return "Motor Z1"
    elif addr == 0x85:
        return "Motor E"
    elif 0x81 <= addr <= 0x8F:
        return "Motor (0x%02X)" % addr
    elif addr in (0xFE, 0xFF):
        return "Broadcast"
    return "Unknown (0x%02X)" % addr


def get_func_desc(addr, func):
    # Box functions
    if 0x01 <= addr <= 0x04 or addr in (0xFE, 0xFF):
        box_funcs = {
            0x04: "AUTO_BUFFER_SET",
            0x05: "BUFFER_STATE",
            0x08: "FILAMENT_MASK",
            0x0A: "BOX_STATE",
            0x0E: "ENCODER_QUERY",
            0x10: "LOAD_STAGE",
            0x11: "RETRACT_PHASE",
            0xA0: "CMD_ASSIGN",
            0xA1: "CMD_DISCOVER",
            0xA2: "CMD_HW_STATUS",
        }
        if func in box_funcs:
            return box_funcs[func]
    # Motor functions
    if 0x81 <= addr <= 0x8F:
        motor_funcs = {
            0x06: "SYS_PARAM",
            0x07: "FLASH_PARAM",
            0x0C: "PROTECTION",
            0x0E: "RS485_ADDR",
            0x0F: "TRANSPARENT",
            0x11: "STALL_MODE",
        }
        if func in motor_funcs:
            return motor_funcs[func]
    # Belt functions
    if addr in (0x21, 0x22):
        belt_funcs = {
            0: "READ_VERSION", 2: "READ_FLASH", 4: "WRITE_FLASH",
            6: "READ_ADC", 8: "MOVE_SLIDER"}
        if func in belt_funcs:
            return belt_funcs[func]
    return "0x%02X" % func


def build_485_frame(addr, func, payload=b"", header_byte=0x00):
    body = build_485_body(addr, func, payload, header_byte=header_byte)
    return bytes([PACK_HEAD]) + body + bytes([crc8(body[1:])])

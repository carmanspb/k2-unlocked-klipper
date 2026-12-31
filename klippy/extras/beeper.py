# K2 Unlocked native Linux input beeper integration.
# SPDX-License-Identifier: GPL-3.0-only
# Source: https://github.com/carmanspb/k2-unlocked-klipper
"""Play a short confirmation cue using the native platform input beeper."""

import fcntl
import os
from pathlib import Path
import struct

BELL_DURATION = 0.1
EV_SND = 0x12
SND_BELL = 0x01
INPUT_EVENT = struct.Struct("@llHHi")


def _read_input_info(fd, number, size):
    # Linux asm-generic EVIOC read request (ARMv7 and host test architectures).
    request = (2 << 30) | (size << 16) | (ord("E") << 8) | number
    data = bytearray(size)
    fcntl.ioctl(fd, request, data, True)
    return data


def _valid_beeper(fd, driver):
    name = _read_input_info(fd, 0x06, 128).rstrip(b"\x00")
    sounds = _read_input_info(fd, 0x20 + EV_SND, 8)
    expected = (b"pwm-beeper",) if driver == "pwm-beeper" else (
        b"gpio-beeper", b"beeper")
    return name in expected and bool(sounds[0] & (1 << SND_BELL))


def _open_beeper(sys_input=Path("/sys/class/input"),
                 dev_input=Path("/dev/input")):
    # Resolve the platform driver, then verify the opened device's native
    # identity and capability. Never assume the touch/beeper event ordering.
    for event in sys_input.glob("event[0-9]*"):
        fd = None
        try:
            driver = (event / "device/device/driver").resolve(
                strict=True).name
            if driver not in ("pwm-beeper", "gpio-beeper"):
                continue
            fd = os.open(dev_input / event.name,
                         os.O_WRONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
            if _valid_beeper(fd, driver):
                return fd
        except OSError:
            pass
        if fd is not None:
            os.close(fd)
    return None


def _bell(fd, enabled):
    event = INPUT_EVENT.pack(0, 0, EV_SND, SND_BELL, int(enabled))
    if os.write(fd, event) != len(event):
        raise OSError("short input event write")


class Beeper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.fd = None
        self.pending = False
        if not config.getboolean("enabled", True):
            return
        self.timer = self.reactor.register_timer(self._pulse)
        self.printer.register_event_handler("external_rfid_reader:applied",
                                            self._scan_applied)
        for event in ("klippy:disconnect", "klippy:shutdown"):
            self.printer.register_event_handler(event, self._shutdown)

    def _scan_applied(self):
        if self.pending or self.fd is not None or self.printer.is_shutdown():
            return
        self.pending = True
        self.reactor.update_timer(self.timer, self.reactor.NOW)

    def _pulse(self, eventtime):
        if self.fd is not None:
            self._stop()
            return self.reactor.NEVER
        self.pending = False
        if self.printer.is_shutdown():
            return self.reactor.NEVER
        try:
            self.fd = _open_beeper()
            if self.fd is not None:
                _bell(self.fd, True)
                return self.reactor.monotonic() + BELL_DURATION
        except OSError:
            self._stop()
        return self.reactor.NEVER

    def _stop(self):
        fd, self.fd = self.fd, None
        if fd is not None:
            try:
                _bell(fd, False)
            except OSError:
                pass
            finally:
                try:
                    os.close(fd)
                except OSError:
                    pass

    def _shutdown(self, *args):
        self.pending = False
        self.reactor.update_timer(self.timer, self.reactor.NEVER)
        self._stop()


def load_config(config):
    return Beeper(config)

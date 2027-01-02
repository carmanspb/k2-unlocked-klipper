# SPDX-License-Identifier: GPL-3.0-or-later
"""Klipper software tests: real local daemon, real IPC/reactor, synthetic PTY.

No actual printer or hardware model is accessed. Run with K2_BUS_BIN pointing
to locally compiled emulator-protocol daemon.
"""
import os
from pathlib import Path
import pty
import select
import subprocess
import tempfile
import threading
import time
import tty
from types import SimpleNamespace

from extras import serial_485
from reactor import SelectReactor


class Device:
    def __init__(self, master):
        self.master = master
        self.writes = []
        self.on_write = None
        self.rx = SimpleNamespace(put=lambda frame: os.write(master, frame))
        self.error = None
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        buf = bytearray()
        try:
            while not self.stop.is_set():
                if not select.select([self.master], [], [], .02)[0]:
                    continue
                buf.extend(os.read(self.master, 1024))
                while len(buf) >= 3 and len(buf) >= buf[2] + 3:
                    size = buf[2] + 3
                    frame = bytes(buf[:size])
                    del buf[:size]
                    assert serial_485.check_485_frame_crc(frame)[0]
                    self.writes.append(frame)
                    if self.on_write is not None:
                        self.on_write(frame)
        except BaseException as exc:
            self.error = exc

    def close(self):
        self.stop.set()
        self.thread.join(1)
        if self.error:
            raise self.error


class Printer:
    def __init__(self, loop, motor_addresses, belt_addresses):
        self.loop = loop
        self.events = {}
        self.motor = SimpleNamespace(
            axes=SimpleNamespace(serial_target_addrs=lambda: motor_addresses),
            _startup_generation=1, _startup_started=True,
            _startup_complete=True, startup_completion_token=lambda: 1)
        self.box = SimpleNamespace(
            _connection_generation=1, operation_depth=0, drivers_ready=True,
            api=SimpleNamespace(active=None),
            change_engine=SimpleNamespace(running_operation=lambda: False),
            external_rfid_context=lambda now: ("idle",))
        self.objects = {
            "gcode": SimpleNamespace(register_command=lambda *a, **k: None),
            "motor_control": self.motor, "box": self.box,
            "toolhead": SimpleNamespace(check_busy=lambda now: (now, now,
                True)),
            "homing": SimpleNamespace(has_active_homing_session=lambda: False),
            "print_stats": SimpleNamespace(state="standby"),
        }
        if belt_addresses:
            self.objects["k2_belt_tension"] = SimpleNamespace(
                addresses=belt_addresses)

    def get_reactor(self): return self.loop
    def lookup_object(self, name, default=None): return self.objects.get(name,
        default)
    def register_event_handler(self, event, callback):
        self.events.setdefault(event, []).append(callback)
    def send_event(self, event, *args):
        for cb in self.events.get(event, []):
            cb(*args)
    def is_shutdown(self): return False
    def get_state_message(self): return "", "ready"


class Config:
    def __init__(self, printer, endpoint):
        self.printer = printer
        self.path = endpoint
    def get_printer(self): return self.printer
    def get_name(self): return "serial_485 serial485"
    def get(self, name,
        default): return self.path if name == "socket" else default
    def getint(self, name, default, **kwargs): return default
    def getfloat(self, name, default, **kwargs): return default


class Fixture:
    def __init__(self, loop=None, model="plus"):
        self.directory = tempfile.TemporaryDirectory(
            prefix="k2-transport-unit-")
        self.endpoint = str(Path(self.directory.name) / "bus.sock")
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        binary = os.environ.get("K2_BUS_BIN")
        if not binary:
            raise RuntimeError("K2_BUS_BIN must name compiled native daemon")
        args = [binary, "--emulator-protocol", os.ttyname(self.slave),
                self.endpoint, "--synthetic-pty"]
        if model is not None:
            args += ["--emulator-model", model]
        self.proc = subprocess.Popen(args, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL)
        self.device = Device(self.master)
        self.loop = loop or SelectReactor()
        motor_addresses = [0x81,0x82,0x83,0x84] if model == "plus" else [0x81,
            0x82]
        belt_addresses = {"X":0x21,"Y":0x22} if model == "plus" else {}
        self.printer = Printer(self.loop, motor_addresses, belt_addresses)
        self.bus = None
        self.thread = None
        self.errors = []
        until = time.monotonic() + 3.
        while not os.path.exists(self.endpoint):
            if self.proc.poll() is not None or time.monotonic() >= until:
                self.close()
                raise RuntimeError("native test daemon startup failed")
            time.sleep(.002)
        if loop is not None:
            self.bus = serial_485.Serial_485_Wrapper(Config(self.printer,
                                                            self.endpoint))

    def connect(self):
        if self.bus is None:
            self.bus = serial_485.Serial_485_Wrapper(Config(self.printer,
                                                            self.endpoint))
        done = self.loop.completion()
        self.printer.register_event_handler(
            "serial_485:ready", lambda: done.complete(True))
        self.bus._handle_connect()
        if not done.wait(self.loop.monotonic() + 2., False):
            raise RuntimeError("native test client did not connect")
        # Synthetic application-level proof, only for this software seam.
        self.printer.send_event("motor_control:bus_strap_state", "restored")

    def verify_cfs(self, address):
        previous = self.device.on_write
        uid = bytes([address]) + bytes(11)
        def reply(frame):
            if frame[1] != address:
                return
            func = frame[4]
            if func == 0xa2:
                data = bytes([1, 0]) + uid
            elif func == 0x0d:
                data = b""
            elif func == 0x08:
                data = b"\x00"
            else:
                raise AssertionError("unexpected lifecycle command " + hex(
                    func))
            self.device.rx.put(serial_485.build_485_frame(address, func, data))
        self.device.on_write = reply
        try:
            from extras.k2_hardware_bus_cfs import initialize
            result = initialize(self.bus, 1, {address: uid}, False, False)
            assert result.online == {address: uid}, result
            self.device.writes.clear()
        finally:
            self.device.on_write = previous

    def verify_motor(self, address):
        """Synthetic modeled startup proof, not a physical pin test."""
        done = threading.Event()
        errors = []
        previous = self.device.on_write
        def prepare(_now):
            try:
                self.printer.motor._startup_complete = False
                self.printer.send_event("motor_control:bus_strap_state","held")
                self.device.on_write = lambda frame: self.device.rx.put(
                    serial_485.build_485_frame(address,0xe,bytes([address])))
                assert self.bus.cmd_send_data_with_response(
                    serial_485.build_485_body(address,0xe,b"\x02"),.5)
                self.printer.send_event("motor_control:bus_strap_state",
                    "restored")
                self.printer.motor._startup_complete = True
                self.printer.send_event("motor_control:startup_settled")
                self.device.writes.clear()
            except BaseException as exc:
                errors.append(exc)
            finally:
                self.device.on_write = previous
                done.set()
        self.loop.register_async_callback(prepare)
        if not done.wait(3.) or errors:
            raise RuntimeError("native test motor verification failed: %s"
                % errors)

    def start_background(self):
        ready = threading.Event()
        def run():
            try:
                def begin(_now):
                    try:
                        self.connect()
                    except Exception as exc:
                        self.errors.append(exc)
                        self.loop.end()
                    finally:
                        ready.set()
                self.loop.register_callback(begin)
                self.loop.run()
            except BaseException as exc:
                self.errors.append(exc)
                ready.set()
            finally:
                self.loop.finalize()
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()
        if not ready.wait(3.) or self.errors:
            self.close()
            raise RuntimeError("native test background loop failed")

    def close(self):
        if self.thread is not None and self.thread.is_alive():
            def stop(_now):
                if self.bus is not None:
                    self.bus._handle_disconnect()
                self.loop.end()
            self.loop.register_async_callback(stop)
            self.thread.join(3.)
        elif self.bus is not None:
            self.bus._handle_disconnect()
        self.proc.terminate()
        self.proc.wait(timeout=3)
        self.device.close()
        os.close(self.master)
        os.close(self.slave)
        self.directory.cleanup()
        if self.errors:
            raise self.errors[0]

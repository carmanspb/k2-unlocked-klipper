"""Run the real native daemon and pinned real reactor against synthetic PTY.

This is not Scribbler or a physical motor test. K2_BUS_BIN must name the
isolated emulator-protocol executable; K2_KLIPPY_SOURCE must be pinned source.
"""
import os
import pty
import select
import subprocess
import sys
import tempfile
import threading
import time
import tty
from pathlib import Path
from types import SimpleNamespace

from test_motor_client import bus


def run_native(quiesce=False, unexpected_wake=False, periodic_recovery=False,
               periodic_failure=False, driver_ready=False):
    klippy = os.environ.get("K2_KLIPPY_SOURCE")
    binary = os.environ.get("K2_BUS_BIN")
    if not (klippy and binary):
        print("SKIP native client test: K2_KLIPPY_SOURCE/K2_BUS_BIN unset")
        return
    sys.path.insert(0, klippy)
    sys.modules["chelper"] = SimpleNamespace(
        get_ffi=lambda: (None, SimpleNamespace(get_monotonic=time.monotonic)))
    import reactor

    with tempfile.TemporaryDirectory(prefix="k2-motor-native-") as tmp:
        endpoint = os.path.join(tmp, "control.sock")
        master, slave = pty.openpty()
        tty.setraw(slave)
        proc = subprocess.Popen([binary, "--emulator-protocol",
                                 os.ttyname(slave), endpoint,
                                 "--emulator-model", "plus", "--synthetic-pty"],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        seen, errors, outcomes = [], [], []
        stop = threading.Event()
        def worker():
            buffer = b""
            try:
                while not stop.is_set():
                    if not select.select([master], [], [], .03)[0]:
                        continue
                    buffer += os.read(master, 512)
                    while len(buffer) >= 3 and len(buffer) >= buffer[2] + 3:
                        packet, buffer = buffer[:buffer[2]+3], buffer[buffer[
                            2]+3:]
                        assert bus.check_485_frame_crc(packet)[0]
                        addr, fn, payload = packet[1], packet[4], packet[5:-1]
                        seen.append((addr, fn, payload))
                        if addr == 0xff:
                            assert fn == 0xe and payload == b"\x01"
                            if unexpected_wake:
                                time.sleep(.02)
                                os.write(master, bus.build_485_frame(
                                    0x81, 0xe, b"\x81"))
                            continue
                        if fn == 0xe:
                            # Pinned startup parser requires address/status.
                            reply = bus.build_485_frame(addr, fn,
                                                        bytes([addr]))
                        elif driver_ready and fn == 5:
                            assert addr == 0x81 and payload == b"\x04"
                            sample = (b"\x00\x00\x00"
                                      if seen.count((addr,fn,payload)) == 1
                                      else b"\x00\x01\x01")
                            reply = bus.build_485_frame(addr, fn, sample)
                        else:
                            if quiesce and fn == 8:
                                time.sleep(.03)
                            reply = bus.build_485_frame(addr, fn,
                                bytes(8 if fn==0xc else 4))
                            if (periodic_recovery and fn == 0xc
                                    and seen.count((addr,fn,payload)) == 1):
                                # A real error response must survive recovery,
                                # not be replaced with a fabricated clear.
                                reply = bus.build_485_frame(
                                    addr,fn,(1<<8).to_bytes(4,
                                        "little")+bytes(4),
                                    header_byte=2)

                        if (periodic_recovery
                            or periodic_failure) and fn == 0xc:
                            # Same original wire lease: fail CRC, then deliver
                            # an independently valid current-owner response.
                            bad = reply[:-1] + bytes([reply[-1] ^ 1])
                            os.write(master, bad)
                            time.sleep(.015)
                            if periodic_failure:
                                continue
                        os.write(master, reply)
            except BaseException as exc:
                errors.append(exc)
        worker_thread = threading.Thread(target=worker, daemon=True)
        worker_thread.start()

        r = reactor.SelectReactor()
        handlers = {}
        motor = SimpleNamespace(axes=SimpleNamespace(
            serial_target_addrs=lambda:[0x81,0x82,0x83,0x84]),
                                _startup_generation=1, _startup_started=True,
                                _startup_complete=False,
                                startup_completion_token=lambda: (
                                    1 if motor._startup_complete else None))
        box = SimpleNamespace(_connection_generation=1, operation_depth=0,
                              api=SimpleNamespace(active=None),
                              change_engine=SimpleNamespace(
                                  running_operation=lambda: None),
                              drivers_ready=False, external_rfid_context=
                                  lambda now: None)
        objects = {"gcode": SimpleNamespace(register_command=lambda *args,
            **kwargs: None),
                   "motor_control": motor, "box": box,
                   "k2_belt_tension": SimpleNamespace(addresses={"X":0x21,
                       "Y":0x22}),
                   "homing": SimpleNamespace(
                       has_active_homing_session=lambda: False),
                   "toolhead": SimpleNamespace(check_busy=lambda now: (now, now,
                       True)),
                   "print_stats": SimpleNamespace(state="standby")}
        class Printer:
            def get_reactor(self): return r
            def lookup_object(self, name,
                default=None): return objects.get(name, default)
            def register_event_handler(self, event, callback):
                handlers.setdefault(event, []).append(callback)
            def send_event(self, event, *args):
                for cb in handlers.get(event, []): cb(*args)
            def is_shutdown(self): return False
            def get_state_message(self): return "", "ready"
        printer = Printer()
        class Config:
            def get_printer(self): return printer
            def get_name(self): return "serial_485 test"
            def get(self, name,
                default): return endpoint if name == "socket" else default
            def getint(self, name, default, **kwargs): return default
            def getfloat(self, name, default, **kwargs): return default

        client = bus.K2HardwareBusClient(Config())
        def exercise(now):
            try:
                # Real Klippy invokes klippy:ready inside assert_no_pause.
                # Reset-generation invalidation must only revoke locally
                # and schedule publication; the physical strap hook waits
                # for ACK later in a legal pausable startup timer.
                client._strap_proof="restored"
                client._strap_epoch=1
                with r.assert_no_pause():
                    printer.send_event("motor_control:bus_strap_state",
                        "invalidated")
                assert client._strap_proof is None
                assert client._context_dirty
                printer.send_event("motor_control:bus_strap_state","unknown")
                assert client._context_facts is not None
                assert not client._context_facts[0] & bus.CTX_STRAP_RESTORED
                printer.send_event("motor_control:bus_strap_state", "held")
                with client.priority_requests():
                    wake = client.cmd_send_data_with_response(
                        bus.build_485_body(0xff, 0xe, b"\x01"), .05)
                    if unexpected_wake:
                        assert wake == bus.build_485_frame(0x81, 0xe, b"\x81")
                    else:
                        assert wake is None
                    result = client.cmd_send_data_with_response(
                        bus.build_485_body(0x81, 0xe, b"\x02"))
                    assert result and result[1] == 0x81
                printer.send_event("motor_control:bus_strap_state", "restored")
                if driver_ready:
                    # One real ABI request returns only after the service
                    # observes explicit not-ready then ready on closed leases.
                    result = client.wait_motor_driver_ready(
                        bus.build_485_body(0x81, 5, b"\x04"), .3)
                    assert result == bus.build_485_frame(0x81, 5,
                        b"\x00\x01\x01")
                    assert seen.count((0x81, 5, b"\x04")) == 2
                motor._startup_complete=True
                printer.send_event("motor_control:startup_settled")
                # CFS initialization remains incomplete; motor protection
                # must be independently admissible in the native daemon.
                protection = bus.build_485_body(0x81,0xc,b"\x0b")
                if periodic_failure:
                    for expected in (bus.BusReadAmbiguous, bus.BusReadFenced):
                        try:
                            client.send_periodic_protection(protection, .1)
                        except expected:
                            pass
                        else:
                            raise AssertionError(
                                "unverified protection observation accepted")
                    # Native admission rejects same-key reuse before TX.
                    assert seen.count((0x81,0xc,b"\x0b")) == 1
                    return
                if periodic_recovery:
                    result = client.send_periodic_protection(protection, 1.)
                    assert result[3] == 2 and result[5:9] == (1<<8).to_bytes(4,
                        "little")
                else:
                    result = client.cmd_send_data_with_response(protection)
                assert result and result[1]==0x81
                # Exact CFS generation handoff revokes only its identity
                # proof. A previously verified motor stays admissible.
                client.authority_transition("identity")
                box._connection_generation += 1
                client.authority_commit("identity")
                result=client.cmd_send_data_with_response(
                    bus.build_485_body(0x81,0xc,b"\x0b"))
                assert result and result[1]==0x81
                with client.request_session() as session:
                    # Unrelated terminal/side eligibility changes must not
                    # revoke a session whose operation/path/identity did not
                    # change.
                    box.drivers_ready=True
                    box.external_rfid_context=lambda now: ("test",)
                    client._ensure_context()
                    result = session.cmd_send_data_with_response(
                        bus.build_485_body(0x81, 8, b"\x11"))
                    assert result and result[1] == 0x81
                if quiesce:
                    # A same-shaped next operation must revoke the old
                    # session token despite identical post-commit flags.
                    with client.request_session() as stale:
                        client.authority_transition("operation")
                        client.authority_commit("operation")
                        try:
                            stale.cmd_send_data_with_response(
                                bus.build_485_body(0x81,8,b"\x11"))
                        except RuntimeError as exc:
                            assert "session authority changed" in str(exc)
                        else:
                            raise AssertionError(
                                "stale session reused authority")
                    begun = r.completion()
                    completed = []
                    def concurrent_read(_now):
                        begun.complete(True)
                        completed.append(client.cmd_send_data_with_response(
                            bus.build_485_body(0x81, 8, b"\x11")))
                    r.register_callback(concurrent_read)
                    assert begun.wait(r.monotonic() + 1., False)
                    assert client._quiesce_if_safe()
                    assert completed and completed[0][1] == 0x81
            except BaseException as exc:
                outcomes.append(exc)
            finally:
                client._handle_disconnect()
                r.end()

        printer.register_event_handler("serial_485:ready",
                                       lambda: r.register_callback(exercise))
        try:
            until = time.monotonic()+3
            while not Path(endpoint).exists() and proc.poll(
                ) is None and time.monotonic()<until:
                time.sleep(.002)
            assert Path(endpoint).exists()
            r.register_callback(lambda now: client._handle_connect())
            r.register_callback(lambda now: r.end(), r.monotonic()+5)
            r.run()
            assert not errors, errors
            assert not outcomes, outcomes
            expected = [(0xff, 0xe, b"\x01"), (0x81, 0xe, b"\x02"),
                        (0x81, 0xc, b"\x0b"), (0x81, 0xc, b"\x0b"),
                        (0x81, 8, b"\x11")]
            if driver_ready:
                expected[2:2] = [(0x81,5,b"\x04")] * 2
            if periodic_failure:
                expected = expected[:3]
            if quiesce:
                expected.append((0x81, 8, b"\x11"))
            assert seen == expected, seen
        finally:
            client._handle_disconnect()
            stop.set()
            worker_thread.join(1)
            proc.terminate()
            out, err = proc.communicate(timeout=3)
            diagnostic = err.decode()
            if not quiesce:
                assert "event=transport_fault" in diagnostic, diagnostic
            else:
                assert "event=stopped" in diagnostic, diagnostic
            os.close(master); os.close(slave)
        assert proc.returncode == (0 if quiesce else 1), proc.returncode

if __name__ == "__main__":
    run_native()
    run_native(quiesce=True)
    run_native(quiesce=True, unexpected_wake=True)
    run_native(periodic_recovery=True)
    run_native(periodic_failure=True)
    run_native(driver_ready=True)
    print("motor native client tests passed")

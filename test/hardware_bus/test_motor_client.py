(
    "Local client ABI checks using pinned Klippy's real reactor and "
    'socketpair peer.\n'
    '\n'
    'Run with K2_KLIPPY_SOURCE=<path>/klippy and a host Python with greenlet.\n'
    'The peer is synthetic: these are IPC tests, not physical '
    'peripheral tests.\n'
)
import os
import socket
import sys
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "klippy"))
from extras import k2_hardware_bus_client as bus


def test_reply_validation():
    body = bus.build_485_body(0x81, 0x0c, b"\x0b")
    response = bus.build_485_frame(0x81, 0x0c, b"\x00")
    assert bus.K2HardwareBusClient._decode_wire_reply(body, response,
        False) == response
    for response in (b"", bus.build_485_frame(0x82, 0xc), b"x"):
        try:
            bus.K2HardwareBusClient._decode_wire_reply(body, response, False)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid response accepted")
    assert bus.K2HardwareBusClient._decode_wire_reply(
        bus.build_485_body(0xff, 0xe, b"\x01"), b"", False) is None
    assert bus.K2HardwareBusClient._timeout_is_legacy_none(body)
    assert not bus.K2HardwareBusClient._timeout_is_legacy_none(
        bus.build_485_body(1, 0xd, b"\x00\x01", header_byte=0xff))
    for mutation in (bus.build_485_body(0xff, 0xe, b"\x01"),
                     bus.build_485_body(0x81, 6, b"\x01\x00\x00\x00"),
                     bus.build_485_body(1, 0x10, b"\x01\x00\x00",
                                        header_byte=0xff),
                     bus.build_485_body(1, 0xd, b"\x01\x02",
                                        header_byte=0xff)):
        assert not bus.K2HardwareBusClient._timeout_is_legacy_none(mutation)


def test_periodic_and_typed_outcomes():
    body = bus.build_485_body(0x81, 0x0c, b"\x0b")
    seen = []
    owner = SimpleNamespace(
        reactor=SimpleNamespace(monotonic=lambda:0.),
        _critical_wire_budget=bus.K2HardwareBusClient._critical_wire_budget,
        _timeout_is_legacy_none=bus.K2HardwareBusClient._timeout_is_legacy_none,
        _waiting_context=lambda body, deadline:1,
        _stats={"admission_busy":0,"admitted_timeouts":0,
                "pre_tx_deferred":0,"read_fenced":0,"read_ambiguous":0},
    )
    for status, outcome in ((bus.DEFERRED,bus.BusDeferred),
                            (bus.FENCED,bus.BusReadFenced),
                            (bus.AMBIGUOUS,bus.BusReadAmbiguous)):
        def rpc(kind, payload, budget, **kwargs):
            seen.append(bus.TRANSACTION.unpack_from(payload))
            return status,b""
        owner._rpc=rpc
        try:
            bus.K2HardwareBusClient._do_wire(
                owner,body,1000,1,0,False,False,False,
                (0,bytes(12),0),None,True)
        except outcome:
            pass
        else:
            raise AssertionError("typed outcome lost")
        assert seen[-1][3] == 1 and seen[-1][4] == bus.REQ_PERIODIC
    # Before-TX deferred read is inactive, not a failed read.
    owner._rpc=lambda *args, **kwargs:(bus.DEFERRED,b"")
    assert bus.K2HardwareBusClient._do_wire(
        owner,body,1000,1,0,False,True,False,
        (0,bytes(12),0),None,False)==(False,None)
    assert owner._stats == {
        "admission_busy":1,"admitted_timeouts":0,
        "pre_tx_deferred":2,"read_fenced":1,"read_ambiguous":1}
    owner._rpc=lambda *args, **kwargs:(bus.TIMEOUT,b"")
    assert bus.K2HardwareBusClient._do_wire(
        owner,body,1000,1,0,False,False,False,
        (0,bytes(12),0),None,True)==(True,None)
    side=bus.build_485_body(0x11,2,b"",header_byte=0xff)
    try:
        bus.K2HardwareBusClient._do_wire(
            owner,side,500,1,0,False,True,False,
            (0,bytes(12),0),None,False)
    except bus.BusReadTimeout as exc:
        assert isinstance(exc,bus.BusReadAmbiguous)
    else:
        raise AssertionError("admitted side timeout did not preserve fence")
    for address in range(1,5):
        for fn, data in ((0x0a,b""),(0x08,b"\x00"),(0x08,b"\x01"),
                         (0x02,b"\x0f"),(0x03,b"\x01")):
            query=bus.build_485_body(address,fn,data,header_byte=0xff)
            try:
                bus.K2HardwareBusClient._do_wire(
                    owner,query,1000,1,0,False,False,False,
                    (0,bytes(12),0),None,False)
            except bus.BusReadTimeout:
                pass
            else:
                raise AssertionError("CFS observation fence not surfaced")
    # Other proven read timeouts retain their pinned ordinary return.
    for address, fn, data, header in ((1,5,b"",0xff),(1,0xa2,b"",0),
                                       (1,0x0e,b"\x01",0xff)):
        query=bus.build_485_body(address,fn,data,header_byte=header)
        assert bus.K2HardwareBusClient._do_wire(
            owner,query,1000,1,0,False,False,False,
            (0,bytes(12),0),None,False)==(True,None)
    assert owner._stats["admitted_timeouts"] == 25
    owner._prepare_body=lambda data:data
    for invalid in (bus.build_485_body(0x81,0x0c,b"\x05"),
                    bus.build_485_body(0x85,0x0c,b"\x0b"),
                    bus.build_485_body(0x81,0xe,b"\x02")):
        try:
            bus.K2HardwareBusClient._submit_wire(
                owner,invalid,1.,1,periodic=True)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid periodic operation admitted")
    # Mixed protocol versions cannot bootstrap a principal.
    stale=bus.HEADER.pack(b"K2",1,bus.COMPLETE,bus.OK,0,0,1)
    try: bus._decode(stale)
    except ValueError: pass
    else: raise AssertionError("old protocol version accepted")



def test_driver_readiness_one_service_request_and_typed_results():
    body=bus.build_485_body(0x82,5,b"\x04")
    ready=bus.build_485_frame(0x82,5,b"\x00\x01\x01")
    calls=[]
    failures=[]
    owner=SimpleNamespace(
        reactor=SimpleNamespace(monotonic=lambda:0.),
        _critical_wire_budget=bus.K2HardwareBusClient._critical_wire_budget,
        _timeout_is_legacy_none=bus.K2HardwareBusClient._timeout_is_legacy_none,
        _decode_wire_reply=bus.K2HardwareBusClient._decode_wire_reply,
        _waiting_context=lambda body,deadline:1,
        _transport_failure=lambda *args:failures.append(args),
        _stats={"admission_busy":0,"admitted_timeouts":0,
                "pre_tx_deferred":0,"read_fenced":0,"read_ambiguous":0})
    def run(status, reply, *, driver_ready=True):
        def rpc(kind,payload,budget,**kwargs):
            calls.append((bus.TRANSACTION.unpack_from(payload),budget,kwargs))
            return status,reply
        owner._rpc=rpc
        return bus.K2HardwareBusClient._do_wire(
            owner,body,300,1,0,False,False,False,
            (0,bytes(12),0),None,False,driver_ready=driver_ready)
    assert run(bus.OK,ready)==(True,ready)
    request,budget,kwargs=calls[-1]
    assert request[2:5]==(300,1,bus.REQ_DRIVER_READY)
    assert budget==bus.DRIVER_READY_POLICY_MAX+bus.CONTROL_BUDGET
    assert kwargs['critical']
    for status,exc in ((bus.NOT_READY,bus.BusDriverNotReady),
                       (bus.TIMEOUT,bus.BusReadTimeout),
                       (bus.AMBIGUOUS,bus.BusReadAmbiguous),
                       (bus.FENCED,bus.BusReadFenced)):
        try: run(status,b"")
        except exc: pass
        else: raise AssertionError("readiness failure not surfaced")
    assert len(calls)==5 and not failures
    for status,reply,flag in ((bus.NOT_READY,ready,True),
                              (bus.NOT_READY,b"",False),
                              (bus.OK,bus.build_485_frame(0x82,5,
                                  b"\x01\x00\x00"),True)):
        try: run(status,reply,driver_ready=flag)
        except RuntimeError: pass
        else: raise AssertionError("invalid readiness completion accepted")
    assert len(failures)==3
    owner._prepare_body=lambda data:data
    for invalid in (bus.build_485_body(0x83,5,b"\x04"),
                    bus.build_485_body(0x81,5,b"\x01"),
                    bus.build_485_body(0x81,0xc,b"\x0b")):
        try: bus.K2HardwareBusClient._submit_wire(owner,invalid,1.,1,
            driver_ready=True)
        except ValueError: pass
        else: raise AssertionError("invalid readiness operation admitted")
    for version in (1,2,3):
        try: bus._decode(bus.HEADER.pack(b"K2",version,bus.COMPLETE,bus.OK,0,0,
            1))
        except ValueError: pass
        else: raise AssertionError("mixed readiness ABI accepted")


def test_capability_declaration_from_constructed_extras_only():
    motor=SimpleNamespace(axes=SimpleNamespace(serial_target_addrs=lambda:[0x82,
        0x81,0x83,0x84]))
    belt=SimpleNamespace(addresses={"X":0x21,"Y":0x22})
    objects={"motor_control":motor,"k2_belt_tension":belt}
    owner=SimpleNamespace(printer=SimpleNamespace(
        lookup_object=lambda name,default=None:objects.get(name,default)),
        _capability_mask=bus.K2HardwareBusClient._capability_mask)
    read=lambda:bus.K2HardwareBusClient._configured_capabilities(owner)
    assert read()==(15,3)
    objects.pop("k2_belt_tension")
    motor.axes.serial_target_addrs=lambda:[0x81,0x82]
    assert read()==(3,0)
    # A generic supported capability shape is not a model approval.
    motor.axes.serial_target_addrs=lambda:[0x81,0x82,0x83]
    assert read()==(7,0)
    for invalid in ([],[0x81],[0x81,0x82,0x82], [0x81,0x82,0x85],
                    [0x81,0x82,True]):
        motor.axes.serial_target_addrs=lambda invalid=invalid:invalid
        try:read()
        except RuntimeError:pass
        else:raise AssertionError("invalid motor capability accepted")
    motor.axes.serial_target_addrs=lambda:[0x81,0x82]
    objects["k2_belt_tension"]=belt
    for addresses in ({},{"X":0x21,"Y":0x21},{"X":0x23}, {"X":True}):
        belt.addresses=addresses
        try:read()
        except RuntimeError:pass
        else:raise AssertionError("invalid belt capability accepted")
    objects.pop("motor_control")
    try:read()
    except RuntimeError:pass
    else:raise AssertionError("missing motor config accepted")

def make_snapshot(epoch, inventory, uid, phase=4):
    from extras.k2_hardware_bus_cfs import HEAD, DEVICE
    verified = DEVICE.pack(1,2,2,4,4,0,0,0,uid)+bytes(2)
    absent = DEVICE.pack(0,0,0,0,0,0,0,0,b"")+bytes(2)
    return HEAD.pack(phase,epoch,inventory,1)+verified+absent*3


def test_progress_validation():
    callback = []
    owner = SimpleNamespace(_instance=10, _generation=20)
    p = bus._Pending(1, 11, 1., None, None,
                     lambda *args: callback.append(args))
    uid = bytes(range(1, 13))
    def event(epoch=10, inventory=30, generation=20, seq=1, mask=1,
              uids=uid+bytes(36)):
        return bus.CFS_PROGRESS_HEADER.pack(epoch, inventory, generation,
                                            seq, mask)+uids
    for bad in (event(epoch=11), event(generation=21), event(seq=2),
                event(mask=0), event(mask=3, uids=uid+uid+bytes(24)),
                event(mask=16), event(inventory=0), event()[:-1]):
        try:
            bus.K2HardwareBusClient._deliver_cfs_progress(owner, p, bad)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid lifecycle event accepted")
    assert not callback
    bus.K2HardwareBusClient._deliver_cfs_progress(owner, p, event())
    assert callback == [(1, {1: uid}, 30)]
    def reject(*events):
        previous = list(callback)
        for bad in events:
            try:
                bus.K2HardwareBusClient._deliver_cfs_progress(owner,p,bad)
            except ValueError:
                pass
            else:
                raise AssertionError("invalid lifecycle scope accepted")
        assert callback == previous
    zero = bytes(48)
    reject(event(), event(seq=2, inventory=31),
           event(seq=2, inventory=31, mask=0, uids=zero))
    # Explicit revocation in the current scope precedes exactly +1, empty.
    bus.K2HardwareBusClient._deliver_cfs_progress(
        owner,p,event(seq=2,mask=0,uids=zero))
    reject(event(seq=3,inventory=32,mask=0,uids=zero),
           event(seq=3,inventory=29,mask=0,uids=zero),
           event(seq=3,inventory=31),
           event(seq=4,inventory=31,mask=0,uids=zero),
           event(seq=3,inventory=31,mask=0))
    bus.K2HardwareBusClient._deliver_cfs_progress(
        owner,p,event(seq=3,inventory=31,mask=0,uids=zero))
    reject(event(seq=4,inventory=30),event(seq=3,inventory=31))
    bus.K2HardwareBusClient._deliver_cfs_progress(
        owner,p,event(seq=4,inventory=31))
    assert callback == [(1,{1:uid},30),(0,{},30),(0,{},31),(1,{1:uid},31)]
    bus.K2HardwareBusClient._validate_cfs_terminal(owner,p,make_snapshot(10,31,
        uid))
    for payload in (make_snapshot(10,30,uid),
                    make_snapshot(10,31,bytes([2])*12),
                    make_snapshot(11,31,uid)):
        try:
            bus.K2HardwareBusClient._validate_cfs_terminal(owner,p,payload)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid terminal current-scope map accepted")
    # A failed terminal snapshot never publishes readiness.
    bus.K2HardwareBusClient._validate_cfs_terminal(
        owner,p,make_snapshot(10,31,bytes([2])*12,phase=5))
    reclaim = bus._Pending(2,13,1.,None,None,None)
    for payload in (bytes([0]),bytes([1])):
        try:
            bus.K2HardwareBusClient._validate_cfs_terminal(owner,reclaim,
                payload)
        except ValueError: pass
        else: raise AssertionError("reclaim success without progress accepted")
    bus.K2HardwareBusClient._deliver_cfs_progress(owner,reclaim,event())
    bus.K2HardwareBusClient._validate_cfs_terminal(owner,reclaim,bytes([1]))
    bus.K2HardwareBusClient._validate_cfs_terminal(owner,reclaim,bytes([0]))
    try:
        bus.K2HardwareBusClient._validate_cfs_terminal(owner,reclaim,bytes([2]))
    except ValueError: pass
    else: raise AssertionError("reclaim mask without proof accepted")


def test_context_scopes():
    from extras.k2_hardware_bus_context import capture_context
    motor = SimpleNamespace(_startup_generation=8, _startup_started=True,
                             _startup_complete=True, is_ready=True,
                             motor_params_init=True,
                             startup_completion_token=lambda: 8)
    engine = SimpleNamespace(running_operation=lambda: False,
                             pending=None, resume_recovery=None)
    box = SimpleNamespace(_connection_generation=4, operation_depth=0,
                          change_engine=engine, api=SimpleNamespace(
                              active=None),
                          drivers_ready=True, external_rfid_context=lambda now:
                              None,
                          _transport_release_address=None)
    stats = SimpleNamespace(state="standby")
    objs = {"motor_control": motor, "box": box, "print_stats": stats,
            "homing": SimpleNamespace(has_active_homing_session=lambda: False),
            "toolhead": SimpleNamespace(check_busy=lambda now: (now, now,
                True))}
    client = SimpleNamespace(
        printer=SimpleNamespace(lookup_object=lambda n,d=None: objs.get(n,d),
                                is_shutdown=lambda: False,
                                get_state_message=lambda: ("","ready")),
        reactor=SimpleNamespace(monotonic=lambda: 1.),
        _home_moves=set(), _print_pending=False,
        _strap_epoch=8, _strap_proof="restored")
    flags, mg, cg = capture_context(client)
    assert (mg, cg) == (8, 4)
    assert flags & bus.CTX_IDLE and flags & bus.CTX_STRAP_RESTORED
    assert flags & bus.CTX_MOTOR_READY
    motor.is_ready = False
    assert not capture_context(client)[0] & bus.CTX_MOTOR_READY
    motor.is_ready = True
    motor.motor_params_init = False
    assert not capture_context(client)[0] & bus.CTX_MOTOR_READY
    motor.motor_params_init = True
    stats.state = "paused"
    engine.resume_recovery = object()
    flags, _, _ = capture_context(client)
    assert flags & bus.CTX_PAUSED and flags & bus.CTX_PRINTING
    assert flags & bus.CTX_CFS_PATH and flags & bus.CTX_RECLAIM_SAFE
    assert not flags & bus.CTX_IDLE
    box.operation_depth = 1
    assert not capture_context(client)[0] & bus.CTX_RECLAIM_SAFE
    box.operation_depth = 0
    engine.resume_recovery = None
    stats.state = "printing"
    box._transport_release_address = 3
    flags, _, _ = capture_context(client)
    assert flags & (1 << 14)
    assert not flags & (bus.CTX_IDLE | bus.CTX_CFS_PATH | bus.CTX_RECLAIM_SAFE)
    box._transport_release_address = None
    motor._startup_generation = 9
    assert not capture_context(client)[0] & bus.CTX_STRAP_RESTORED


def test_scoped_mutation_authority():
    uid = bytes(range(1,13))
    box = SimpleNamespace(box_ids={1:uid},native_wire_scope=lambda:(1,uid,3))
    owner = SimpleNamespace(
        printer=SimpleNamespace(lookup_object=lambda n,d=None: box),
        _context_epochs=dict(operation=4,path=5,identity=6),
        _revoked_authority=set())
    body = bus.build_485_body(1,0xd,b"\x03\x02",header_byte=0xff)
    scope, epochs = bus.K2HardwareBusClient._scope_for_wire(owner,body)
    assert scope == (1,uid,3) and epochs == (4,5,6)
    read = bus.build_485_body(1,0xa,header_byte=0xff)
    assert bus.K2HardwareBusClient._scope_for_wire(owner,read)==((0,bytes(12),
        0),None)
    for getter in (lambda:None,lambda:(2,uid,3),lambda:(1,bytes(12),3)):
        box.native_wire_scope=getter
        try: bus.K2HardwareBusClient._scope_for_wire(owner,body)
        except RuntimeError: pass
        else: raise AssertionError("wrong/unowned scope admitted")
    box.native_wire_scope=lambda:(1,uid,3)
    owner.reactor=SimpleNamespace(monotonic=lambda: 0.)
    owner._critical_wire_budget=bus.K2HardwareBusClient._critical_wire_budget
    def changed(_body,_deadline):
        owner._context_epochs["operation"]+=1
        return 2
    owner._waiting_context=changed
    owner._rpc=lambda *a,**k: (_ for _ in ()).throw(
        AssertionError("stale operation sent on IPC"))
    try:
        bus.K2HardwareBusClient._do_wire(owner,body,500,1,0,False,False,
                                        False,scope,epochs,False)
    except RuntimeError as exc:
        assert "authority changed" in str(exc)
    else: raise AssertionError("stale scoped operation admitted")


def test_authority_transition_owner():
    caller=[object()]
    first=caller[0]
    acks=[]
    owner=SimpleNamespace(_context_epochs=dict(operation=1,path=1,identity=1),
                          _revoked_authority={},_connected=True,
                          _caller=lambda:caller[0],
                          _ensure_context=lambda:acks.append(True))
    bus.K2HardwareBusClient.authority_transition(owner,"operation")
    assert owner._revoked_authority["operation"] is first
    caller[0]=object()
    for method in (bus.K2HardwareBusClient.authority_transition,
                   bus.K2HardwareBusClient.authority_commit):
        try: method(owner,"operation")
        except RuntimeError: pass
        else: raise AssertionError("foreign authority owner allowed")
    assert owner._revoked_authority["operation"] is first
    assert owner._context_epochs["operation"]==2 and len(acks)==1
    caller[0]=first
    bus.K2HardwareBusClient.authority_commit(owner,"operation")
    assert not owner._revoked_authority and len(acks)==2


def test_reactor_exchange(fault_mode=None,fault_reason=2):
    klippy = os.getenv("K2_KLIPPY_SOURCE")
    if not klippy:
        print("SKIP actual-reactor test: K2_KLIPPY_SOURCE unset")
        return
    sys.path.insert(0, klippy)
    # Only replace native clock FFI, not scheduling, sockets or greenlets.
    sys.modules["chelper"] = SimpleNamespace(
        get_ffi=lambda: (None, SimpleNamespace(get_monotonic=time.monotonic)))
    import reactor

    with tempfile.TemporaryDirectory(prefix="k2-bus-client-") as tmp:
        endpoint = os.path.join(tmp, "test.sock")
        server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        server.bind(endpoint)
        server.listen()
        errors = []
        seen = []

        def peer():
            try:
                conn, _ = server.accept()
                with conn:
                    while True:
                        packet = conn.recv(8192)
                        if not packet:
                            return
                        magic, ver, kind, _, _, length, \
                            ident = bus.HEADER.unpack_from(packet)
                        data = packet[bus.HEADER.size:]
                        assert (magic, ver, length) == (b"K2", bus.IPC_VERSION,
                            len(data))
                        seen.append(kind)
                        payload, status = b"", bus.OK
                        if kind == bus.HELLO:
                            assert data == b"K\x0f\x03"
                            if fault_mode=="eof":
                                return
                            if fault_mode=="fault":
                                fatal=bus.FAULT_EVENT_DATA.pack(123,456,0,0,2)
                                conn.send(bus.HEADER.pack(b"K2",bus.IPC_VERSION,
                                    bus.FAULT_EVENT,
                                          bus.FAULT,0,len(fatal),2)+fatal)
                                continue
                            # Cached verified motor masks may never bootstrap
                            # a fresh principal and should not emit ready.
                            payload = bus.HELLO_SNAPSHOT.pack(
                                123,456,1,1 if fault_mode=="bad_snapshot"
                                    else 0,
                                0,3 if fault_mode=="capability_mismatch"
                                    else 15,3)
                        elif kind == bus.PING:
                            payload = bus.HELLO_STATE.pack(123,456)
                        elif kind == bus.SET_CONTEXT:
                            assert bus.CONTEXT.unpack(data)[0] == 456
                        elif kind in (11,13):
                            uid = bytes([1])*12
                            for seq,inv,mask in ((1,77,1),(2,77,0),(3,78,0),(4,
                                78,1)):
                                progress = bus.CFS_PROGRESS_HEADER.pack(
                                    123,inv,456,seq,mask)+(uid+bytes(
                                        36) if mask else bytes(48))
                                conn.send(bus.HEADER.pack(b"K2",bus.IPC_VERSION,
                                    bus.CFS_PROGRESS,
                                           bus.OK,0,len(progress),
                                               ident)+progress)
                            payload = (make_snapshot(123,78,uid)
                                       if kind==11 else bytes([1]))
                        elif kind == bus.REQUEST:
                            if seen.count(bus.REQUEST) == 3:
                                fatal = bus.FAULT_EVENT_DATA.pack(123, 456,
                                    ident, 0, fault_reason)
                                conn.send(bus.HEADER.pack(b"K2",bus.IPC_VERSION,
                                    bus.FAULT_EVENT,
                                    bus.FAULT,0,len(fatal),2)+fatal)
                                continue
                            token, revision, ms, attempts, flags, reserved, \
                                scoped_addr, uid, mask = \
                                    bus.TRANSACTION.unpack_from(data)
                            assert revision and token == 0 and ms == 1000 \
                                and attempts == 1 and reserved == 0
                            assert scoped_addr == mask == 0 and uid == bytes(12)
                            body = data[bus.TRANSACTION.size:]
                            if flags & bus.REQ_IDLE_ONLY:
                                status = bus.BUSY
                            else:
                                time.sleep(.03)
                                payload = bus.build_485_frame(body[0], body[3],
                                    bytes(8))
                        else:
                            raise AssertionError(kind)
                        conn.send(bus.HEADER.pack(b"K2", bus.IPC_VERSION,
                            bus.COMPLETE,
                                                  status, 0, len(payload),
                                                      ident)+payload)
            except BaseException as exc:
                errors.append(exc)

        t = threading.Thread(target=peer, daemon=True)
        t.start()
        r = reactor.SelectReactor()
        ticks = []
        handlers = {}
        results = []
        class Printer:
            def get_reactor(self): return r
            def lookup_object(self, name, default=None):
                if name == "gcode":
                    return SimpleNamespace(register_command=lambda *args,
                        **kwargs: None)
                if name == "motor_control":
                    return SimpleNamespace(axes=SimpleNamespace(
                        serial_target_addrs=lambda:[0x81,0x82,0x83,0x84]),
                        startup_completion_token=lambda:None)
                if name == "k2_belt_tension":
                    return SimpleNamespace(addresses={"X":0x21,"Y":0x22})
                return default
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
        def tick(now):
            ticks.append(now)
            return now + .005
        r.register_timer(tick, r.NOW)

        def exercise(now):
            try:
                body = bus.build_485_body(0x81, 0xc, b"\x0b")
                assert client.cmd_send_data_with_response(
                    body) == bus.build_485_frame(0x81, 0xc, bytes(8))
                assert len(ticks) > 2, "IPC blocked reactor timer"
                assert client.try_send_data_with_response(body, 1.) == (False,
                    None)
                progress = []
                status, payload = client._rpc(
                    11, b"", 1., progress_cb=lambda *args: progress.append(
                        args))
                assert status == bus.OK
                expected = [(1,{1:bytes([1])*12},77),(0,{},77),
                            (0,{},78),(1,{1:bytes([1])*12},78)]
                assert progress == expected
                assert payload == make_snapshot(123,78,bytes([1])*12)
                progress.clear()
                status, payload = client._rpc(
                    13,b"",1.,progress_cb=lambda *args: progress.append(args))
                assert status == bus.OK and payload == bytes([1])
                assert progress == expected
                try:
                    client.cmd_send_data_with_response(body)
                except RuntimeError:
                    assert not client.get_status(r.monotonic())["connected"]
                    r.pause(r.monotonic()+.01)
                    expected="send_error" if fault_reason==2 else "reader_error"
                    assert expected in disconnect_events,disconnect_events
                else:
                    raise AssertionError(
                        "daemon fault did not fail outstanding request")
            except BaseException as exc:
                results.append(exc)
            finally:
                client._handle_disconnect()
                r.end()

        ready_events=[]
        disconnect_events=[]
        def on_ready():
            ready_events.append(True)
            if fault_mode is None:
                r.register_callback(exercise)
        def on_disconnect(reason):
            disconnect_events.append(reason)
            if fault_mode:
                r.end()
        printer.register_event_handler("serial_485:ready",on_ready)
        printer.register_event_handler("serial_485:disconnect",on_disconnect)
        def connect(_now):
            client._handle_connect()
            if fault_mode:
                try:
                    client.cmd_send_data_with_response(
                        bus.build_485_body(0x81,0xc,b"\x0b"))
                except RuntimeError:
                    pass
                else:
                    results.append(AssertionError(
                        "pre-handshake application request admitted"))
        r.register_callback(connect)
        r.register_callback(lambda now: r.end(), r.monotonic()+3)
        try:
            r.run()
        finally:
            client._handle_disconnect()
            t.join(1)
            server.close()
        assert not errors, errors
        assert not results, results
        if fault_mode:
            assert seen == [bus.HELLO], seen
            assert not ready_events and disconnect_events
            assert not client._pending and not client._out
        else:
            assert seen.count(bus.REQUEST) == 3, seen
            assert bus.SET_CONTEXT in seen and ready_events == [True]
        assert not client.get_status(r.monotonic())["connected"]


if __name__ == "__main__":
    test_reply_validation()
    test_periodic_and_typed_outcomes()
    test_driver_readiness_one_service_request_and_typed_results()
    test_capability_declaration_from_constructed_extras_only()
    test_progress_validation()
    test_context_scopes()
    test_scoped_mutation_authority()
    test_authority_transition_owner()
    test_reactor_exchange()
    test_reactor_exchange(fault_reason=9)
    test_reactor_exchange(fault_reason=10)
    test_reactor_exchange(fault_reason=11)
    for mode in ("eof","bad_snapshot","capability_mismatch","fault"):
        test_reactor_exchange(mode)
    print("motor client IPC tests passed")

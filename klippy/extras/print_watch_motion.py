# Read-only filament and executed-motion telemetry for Print Watch.
from collections import deque
import logging
import math
import re

_DIRECT_MOVE = re.compile(r"^\s*G0*[01](?=\s|[A-Z;]|$)", re.I)
# Creality Print and OrcaSlicer use FEATURE, PrusaSlicer and Cura use TYPE.
_ARC = re.compile(r"^\s*G0*[23](?=\s|[A-Z;]|$)", re.I)
_RETRACTION = re.compile(r"^\s*G1[01](?=\s|;|$)", re.I)
_DEPOSITION = frozenset((
    "outer wall", "inner wall", "overhang wall", "sparse infill",
    "internal solid infill", "top surface", "bottom surface", "bridge",
    "internal bridge", "gap infill", "support", "support interface",
    "external perimeter", "perimeter", "overhang perimeter", "internal infill",
    "solid infill", "top solid infill", "bridge infill", "gap fill",
    "support material", "support material interface", "skirt", "brim",
    "wall-inner", "wall-outer", "skin", "fill", "support-interface",
    "skirt/brim",
))
_PURGE = frozenset(("prime tower", "prime-tower", "purge tower", "wipe tower",
                    "purge", "flush", "flushing"))
_SOURCE = "MCU-time-clipped Klipper extruder trajectory"
_MAX_MOVES = 8192
_LEASE_SECONDS = 3.


def _integral(move, offset):
    accel_t, cruise_t, decel_t, start_v, cruise_v, accel = move
    a = max(0., min(offset, accel_t))
    c = max(0., min(offset - accel_t, cruise_t))
    d = max(0., min(offset - accel_t - cruise_t, decel_t))
    return a * (start_v + .5 * a * accel) + c * cruise_v + (
        d * (cruise_v - .5 * d * accel))


class PrintWatchMotion:
    def __init__(self, printer):
        self.printer = printer
        self.now = printer.get_reactor().monotonic
        self.sd = self.toolhead = self.mcu = None
        self.arcs = self.firmware_retraction = False
        self.available = None
        self.invalidated_at = float("-inf")
        self.lease = float("-inf")
        self.active = False
        self.deposition_started = False
        self.sequence = self.generation = self.session = 0
        self.moves = deque()
        self.ignore_until = 0.
        self.last_time = None
        self.debt = self.forward = self.deposition = 0.
        self.excluded = 0
        self.sample = {"state": "inactive", "sequence": 0}
        for event, cb in (
            ("klippy:ready", self.ready),
            ("klippy:disconnect", self.stop),
            ("print_stats:paused", self.interrupt),
            ("pause_resume:resumed", self.interrupt),
            ("pause_resume:cancelled", self.stop),
            ("extruder:activate_extruder", self.interrupt),
            ("box:operation_started", self.interrupt),
            ("box:telemetry_disconnected", self.interrupt),
            ("box:poll_sample", self.poll_sample),
        ):
            printer.register_event_handler(event, cb)

    def ready(self):
        self.sd = self.printer.lookup_object("virtual_sdcard", None)
        self.toolhead = self.printer.lookup_object("toolhead", None)
        self.mcu = self.printer.lookup_object("mcu", None)
        self.arcs = self.printer.lookup_object("gcode_arcs", None) is not None
        self.firmware_retraction = (
            self.printer.lookup_object("firmware_retraction", None) is not None)
        box = self.printer.lookup_object("box", None)
        self.available = (self.sd is not None and self.toolhead is not None
                          and self.mcu is not None
                          and box is not None)
        if not self.available:
            self._publish("unavailable")

    def _publish(self, state, **fields):
        self.sequence += 1
        self.sample = dict(state=state, sequence=self.sequence,
                           session=self.session, **fields)

    def interrupt(self, *_args):
        self.invalidated_at = self.now()
        self.last_time = None
        self.generation += 1
        self.debt = 0.
        if self.active:
            self._publish("unknown")

    def start(self):
        self.session += 1
        self.deposition_started = False
        self.forward = self.deposition = 0.
        self.excluded = 0
        self.interrupt()
        self.active = True
        self._publish("waiting_for_deposition")

    def stop(self, *_args):
        self.active = False
        self.interrupt()
        self.moves.clear()
        self._publish("inactive")

    def observe_move(self, move):
        if not self.active or not move.axes_d[3] or self.now() > self.lease:
            return
        try:
            line = self.sd.dispatch_line or ""
            direct = (_DIRECT_MOVE.match(line) is not None
                      or (self.arcs and _ARC.match(line) is not None))
            retract = (self.firmware_retraction
                       and _RETRACTION.match(line) is not None)
            xy = any(move.axes_d[:2])
            feature = self.sd.dispatch_feature
            eligible = direct and feature in _DEPOSITION and xy
            e_only = (direct or retract) and not xy
            self._attach_timing(move, eligible, e_only, feature in _PURGE)
        except Exception:
            self._disable()

    def _attach_timing(self, move, eligible, e_only, purge):
        generation = self.generation

        def record(end):
            try:
                duration = move.accel_t + move.cruise_t + move.decel_t
                shape = (move.accel_t, move.cruise_t, move.decel_t,
                         move.start_v, move.cruise_v, move.accel)
                if len(self.moves) >= _MAX_MOVES:
                    self.ignore_until = end
                    self.moves.clear()
                    self.interrupt()
                    return
                self.moves.append((end - duration, end, shape, move.axes_r[3],
                                   eligible, e_only, purge, generation))
            except Exception:
                self._disable()

        move.timing_callbacks.append(record)

    def _disable(self):
        self.available = False
        if self.toolhead is not None:
            self.toolhead.move_observer = None
        self.stop()
        self._publish("unavailable")
        logging.exception("print_watch motion telemetry disabled")

    def _integrate(self, stamp):
        previous = self.last_time
        self.last_time = stamp
        if previous is None or stamp <= previous:
            previous = stamp
        while self.moves:
            (start, end, shape, ratio, eligible, e_only,
             purge, generation) = self.moves[0]
            if start >= stamp:
                break
            lo, hi = max(start, previous), min(end, stamp)
            if hi > lo:
                distance = ratio * (_integral(shape, hi - start)
                                    - _integral(shape, lo - start))
                self._credit(distance, hi - lo,
                             eligible, e_only, purge, generation)
            if end > stamp:
                break
            self.moves.popleft()

    def _credit(self, distance, duration, eligible, e_only, purge, generation):
        if generation != self.generation:
            self.excluded += 1
        elif purge:
            self.debt = 0.
            self.excluded += 1
        elif distance < 0. and (eligible or e_only):
            self.debt -= distance
        elif distance > 0.:
            repaid = min(distance, self.debt) if eligible or e_only else 0.
            self.debt -= repaid
            forward = distance - repaid
            if eligible:
                self.forward += forward
                self.deposition += duration * forward / distance
                self.deposition_started |= forward > 1.e-7
            elif forward > 1.e-7:
                self.excluded += 1
        elif distance < 0.:
            self.excluded += 1

    def poll_sample(self, box, snap):
        if self.now() > self.lease:
            if self.toolhead is not None:
                self.toolhead.move_observer = None
            return
        if not self.active or self.available is False:
            return
        try:
            self._read_sample(box, snap)
        except Exception:
            self._disable()

    def _read_sample(self, box, snap):
        owner = box.tracking_owner
        stats = self.printer.lookup_object("print_stats")
        pause = self.printer.lookup_object("pause_resume", None)
        extruder = self.toolhead.get_extruder() if self.toolhead else None
        stepper = getattr(extruder, "extruder_stepper", None)
        if (self.sd is None or self.mcu is None or stepper is None
                or stepper.stepper.get_trapq() != extruder.get_trapq()
                or snap.loaded_slot == box.external_slot):
            self._publish("unavailable")
            return
        if (stats.state != "printing" or (pause is not None and
                (pause.is_paused or pause.pause_command_sent)) or
                box.operation_depth or box.runout_active or snap.conflict or
                not snap.data_ready or snap.filament_detected is not True or
                owner is None or owner.slot != snap.loaded_slot
                or not snap.tracking or snap.status_code != 0
                or snap.encoder_mm is None or not math.isfinite(snap.encoder_mm)
                or snap.encoder_reply_time is None
                or snap.encoder_request_time < self.invalidated_at):
            self._publish("unknown")
            return
        stamp = (snap.encoder_request_time + snap.encoder_reply_time) * .5
        move_time = self.mcu.estimated_print_time(stamp)
        if move_time <= self.ignore_until or not math.isfinite(move_time):
            self._publish("unknown")
            return
        self._integrate(move_time)
        if not self.deposition_started:
            self._publish("waiting_for_deposition")
            return
        self._publish("sample", slot=owner.slot, epoch=owner.epoch,
                      generation=self.generation, time=stamp,
                      request_time=snap.encoder_request_time,
                      encoder_mm=snap.encoder_mm, forward_mm=self.forward,
                      deposition_seconds=self.deposition,
                      excluded=self.excluded, source=_SOURCE)

    def get_status(self, eventtime):
        # Klipper calls get_status while Moonraker has this object subscribed.
        if self.available is False:
            return {"sample": {"state": "unavailable",
                               "sequence": self.sequence}}
        if eventtime > self.lease:
            self.moves.clear()
            self.interrupt()
        if self.available and self.toolhead.move_observer is None:
            self.toolhead.move_observer = self.observe_move
        self.lease = eventtime + _LEASE_SECONDS
        return {"sample": self.sample}

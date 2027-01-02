# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# Ported from Jacob10383/kalico at
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350, klippy/extras/box_change.py.
# Reload sequencing adapted from Jacob10383/kalico commits
# c791d8404ff73be0fa673eded3a1091c08dfc229 and
# c00aea107ab59086b140d76d38babc2224a547e3.
# Modified for K2 Unlocked Klipper on 2026-12-05.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Tool-change, unload, runout, and purge sequencing for the CFS box.

Live hardware determines reversible progress, while the few irreversible
steps are checkpointed for safe same-command retries.
"""

import copy
import logging
import math
import os
from contextlib import ExitStack, nullcontext
from dataclasses import dataclass

from extras import box_protocol
from extras.box_gcode import (
    STOCK_CFS_ERROR, read_metadata, tool_change_has_tower_purge,
)
from extras.display_status import activity, temperature_message
from extras.motion_limits import saved_motion, service_extrude

FILAMENT_AREA = math.pi * (1.75 / 2.0) ** 2
PURGE_CHUNK_MM = 100.0
EXTERNAL_PULL_MM = 125.0
EXTERNAL_FEED_MM = 30.0
TAIL_POST_SENSOR_MM = 80.0
RUNOUT_RETRACT_MM = 3.0
EXTERNAL_WAIT = 30.0
SENSOR_POLL = 0.1
TEMP_TOLERANCE = 2.0
UNLOAD_TIP_MM = 2.0
LOOSE_TEMP_FLOOR = 5.0
TEMP_POLL = 0.5
LONG_TEMP_WAIT = 5.0
SNAP_RETRACT_MM = 1.2
# The CFS answers nothing while it pulls the path back, so its progress is
# estimated at the hub's measured pull speed and never shown as finished.
UNLOAD_ESTIMATE_RATE = 110.0
UNLOAD_ESTIMATE_CAP = 0.97
SERVICE_STATE = "box_change_recovery"
# What a paused print needs next. Cancelling is always possible and unsaid.
RETRY_ACTION = "Resume to try again."
LOAD_FILAMENT_ACTION = "Load filament, then resume."
LOAD_SLOT_ACTION = "Load a slot, then resume."
PULL_EXTERNAL_ACTION = "Pull the filament out of the extruder."
INSERT_EXTERNAL_ACTION = (
    "Insert filament from the spool holder until the sensor detects it.")
CHANGE_EXTERNAL_ACTION = (
    "Pull out the old filament. Insert the new filament until the sensor"
    " detects it.")
FILAMENT_PROMPTS = {
    "insert": ("Insert filament", INSERT_EXTERNAL_ACTION),
    "pull": ("Pull out filament", PULL_EXTERNAL_ACTION),
    "change": ("Change filament", CHANGE_EXTERNAL_ACTION),
}


class UserStep(Exception):
    """A change stops for something only the user can do with the filament.

    A print never waits at the printhead for a person: it pauses, and RESUME
    is how the user says it is done. Outside a print the change ends with
    idle_message, and selecting the slot again carries on.
    """

    def __init__(
        self, reason, action, idle_message=None, release_extruder=False,
        prompt_kind=None, expected_attendance=False,
    ):
        Exception.__init__(self, reason)
        self.reason = reason
        self.action = action
        self.idle_message = idle_message
        self.release_extruder = release_extruder
        self.prompt_kind = prompt_kind
        self.expected_attendance = expected_attendance


@dataclass
class ChangeRequest:
    target: int
    source: object
    flush: bool
    print_context: bool
    kind: str = "normal"
    retracted_source: object = None
    cut_source: object = None
    extruder_released_source: object = None
    flush_done: bool = False
    prepared_filament: bool = False
    final_prime_pending: bool = False
    last_step: str = None
    last_error: str = None
    pre_box_target: object = None
    source_tool: object = None
    target_tool: object = None
    runout_recovery: bool = False
    return_position: object = None
    service_z: object = None
    rebase_pause: bool = False
    settled_temperature: object = None
    chute_flush_volume: object = None
    purge_in_prime_tower: bool = False
    manual_load: bool = False
    consumed_source_temperature: object = None
    replacement_identity: object = None


class Operation:
    """What a Box command is doing, step by step, for printer.box.operation.

    Steps are planned up front and may be inserted (a heat wait that was not
    expected) or skipped (a cut with nothing loaded) as the command runs.
    Progress in mm is either reported (the CFS odometer) or estimated from a
    rate while a move runs that cannot be read back.
    """

    def __init__(
        self,
        reactor,
        kind,
        source,
        target,
        source_tool=None,
        target_tool=None,
        steps=(),
    ):
        self.reactor = reactor
        self.kind = kind
        self.source = source
        self.target = target
        self.source_tool = source_tool
        self.target_tool = target_tool
        self.steps = [self._new(name) for name in steps]
        self.active = None
        self.state = "running"
        self.message = None
        self.since = reactor.monotonic()
        self.motion = None

    @staticmethod
    def _new(name, state="pending"):
        return {
            "name": name,
            "state": state,
            "done_mm": None,
            "total_mm": None,
            "estimated": False,
            "temperature": None,
        }

    def step(self, name, temperature=None, total_mm=None):
        """Make name the active step; earlier steps not reached are skipped."""
        if self.active is not None and self.steps[self.active]["name"] == name:
            current = self.steps[self.active]
        else:
            self._close_active()
            start = 0 if self.active is None else self.active + 1
            index = next(
                (
                    i
                    for i in range(start, len(self.steps))
                    if self.steps[i]["name"] == name
                    and self.steps[i]["state"] == "pending"
                ),
                None,
            )
            if index is None:
                index = start
                self.steps.insert(index, self._new(name))
            for skipped in self.steps[start:index]:
                if skipped["state"] == "pending":
                    skipped["state"] = "skipped"
            current = self.steps[index]
            current["state"] = "active"
            self.active = index
        if temperature is not None:
            current["temperature"] = float(temperature)
        if total_mm is not None:
            current["total_mm"] = float(total_mm)

    def planned(self, name):
        """Whether name is still to come."""
        start = 0 if self.active is None else self.active + 1
        return any(
            step["name"] == name and step["state"] == "pending"
            for step in self.steps[start:]
        )

    def progress(self, done_mm, total_mm=None, estimated=False):
        """Set how far the active step has moved, in mm."""
        if self.active is None:
            return
        self.motion = None
        current = self.steps[self.active]
        current["done_mm"] = max(0.0, float(done_mm))
        current["estimated"] = bool(estimated)
        if total_mm is not None:
            current["total_mm"] = float(total_mm)

    def moving(self, done_mm, until_mm, rate, estimated=False):
        """A move from done_mm toward until_mm at rate mm/s is under way."""
        if self.active is None:
            return
        self.progress(done_mm, estimated=estimated)
        self.motion = (
            float(done_mm),
            float(until_mm),
            float(rate),
            self.reactor.monotonic(),
        )

    def _done_mm(self, eventtime):
        start, until, rate, started = self.motion
        return min(until, start + max(0.0, eventtime - started) * rate)

    def _close_active(self):
        if self.active is None:
            return
        current = self.steps[self.active]
        if self.motion is not None:
            current["done_mm"] = self.motion[1]
            self.motion = None
        current["state"] = "done"

    def finish(self):
        self._close_active()
        self.active = None
        for step in self.steps:
            if step["state"] == "pending":
                step["state"] = "skipped"

    def stop(self, state, message):
        """The command ended while waiting on the user or after failure."""
        if self.motion is not None:
            self.steps[self.active]["done_mm"] = self._done_mm(
                self.reactor.monotonic()
            )
            self.motion = None
        self.state = state
        self.message = message
        self.since = self.reactor.monotonic()

    def status(self, eventtime):
        steps = []
        for index, step in enumerate(self.steps):
            if step["state"] == "skipped":
                continue
            step = dict(step)
            if index == self.active and self.motion is not None:
                step["done_mm"] = self._done_mm(eventtime)
            for key in ("done_mm", "total_mm"):
                if step[key] is not None:
                    step[key] = round(step[key], 1)
            steps.append(step)
        return {
            "kind": self.kind,
            "state": self.state,
            "source": self.source,
            "target": self.target,
            "source_tool": self.source_tool,
            "target_tool": self.target_tool,
            "elapsed": int(max(0.0, eventtime - self.since)),
            "message": self.message,
            "steps": steps,
        }


@dataclass(frozen=True)
class ResumeRecovery:
    target: object
    reason: str
    automatic: bool
    action: str
    expected_attendance: bool = False


@dataclass(frozen=True)
class PauseThermalState:
    target: object


class BoxChangeEngine:
    """One change executor composed by ``Box``.

    It checkpoints source retraction, source cutting, and destination flushing.
    Reissuing the same T command resumes this request. A different target
    replaces it while retaining any saved runout position until the replacement
    succeeds.
    """

    def __init__(self, box, config):
        self.box = box
        self.printer = box.printer
        self.gcode = box.gcode
        self.pause_resume = box.pause_resume
        self.retract_length = config.getfloat(
            "retract_length", 30.0, minval=0.0
        )
        self.flush_multiplier = config.getfloat(
            "flush_multiplier", 1.0, above=0.0
        )
        self.nozzle_wait_timeout = config.getfloat(
            "nozzle_wait_timeout", 180.0, above=0.0
        )
        self.purge_speed = config.getfloat("purge_speed", 20.0, above=0.0)
        self.hotend_feed_speed = config.getfloat(
            "hotend_feed_speed", 15.0, above=0.0
        )
        self.hotend_feed_length = config.getfloat(
            "hotend_feed_length", 63.0, minval=0.0
        )
        self.print_prime_speed = config.getfloat(
            "print_prime_speed", 15.0, above=0.0
        )
        self.print_prime_length = config.getfloat(
            "print_prime_length", 15.0, minval=0.0
        )
        self.fallback_purge_length = config.getfloat(
            "fallback_purge_length", 100.0, minval=0.0
        )
        # Older printer profiles still use fallback_purge_length.
        self.purge_loaded = config.getfloat(
            "purge_loaded", self.fallback_purge_length, minval=0.0
        )
        self.purge_same = config.getfloat(
            "purge_same", self.fallback_purge_length, minval=0.0
        )
        self.purge_color = config.getfloat(
            "purge_color", self.fallback_purge_length, minval=0.0
        )
        self.purge_unknown = config.getfloat(
            "purge_unknown", self.fallback_purge_length, minval=0.0
        )
        self.default_temp = config.getint(
            "default_temp", 220, minval=170, maxval=350
        )
        self.toolchange_z_hop = config.getfloat(
            "toolchange_z_hop", 2.0, minval=0.0
        )
        # The External filament is backed out of the extruder and waits in
        # the printhead for the user to pull it out.
        self.external_released = False
        self.operation = None
        self.pending = None
        self.matrix = None
        self.purge_in_prime_tower = False
        self.temp_print = None
        self.temp_initial_layer = None
        self.filament_max_volumetric_speed = None
        self.parsed_epoch = None
        self.prepared_epoch = None
        self.last_purge_length = 0.0
        # External filament can be replaced by hand while Klipper is down.
        self.external_confirmed = False
        self.external_seen_empty = False
        self.purge_retract_pending = False
        self.pause_retract = None
        self.pause_prime_completed = False
        self.pause_service_needs_clean = False
        self.resume_recovery = None
        self.filament_prompt_open = None
        self.startup_service_temperature = None
        self.startup_service_target_applied = None
        self.manual_attendance = None
        self.resume_prepared = False
        self.pause_thermal = None
        self.reset_print_mapping()

    # ------------------------------------------------------------------
    # Public entry points owned and registered by Box
    # ------------------------------------------------------------------

    def reset_print_mapping(self):
        self.purge_retract_pending = False
        self.external_start_pending = False
        self.print_tools = {}
        self.tool_map = {}
        self.mapping_filename = None
        self.active_tool = None
        self.active_slot = None

    def mapping_status(self):
        return {
            "filename": self.mapping_filename,
            "map": {str(tool): slot for tool, slot in self.tool_map.items()},
            "active_tool": self.active_tool,
            "active_slot": self.active_slot,
        }

    def mapping_checkpoint(self):
        """Persist external slot identities across CFS topology changes."""
        state = self.mapping_status()
        state["map"] = {
            tool: self.box._runtime_slot_key(slot)
            for tool, slot in state["map"].items()
        }
        if self.active_slot is not None:
            state["active_slot"] = self.box._runtime_slot_key(self.active_slot)
        return state

    def restore_print_mapping(self, state):
        self.reset_print_mapping()
        if state is None or state.get("filename") is None:
            return
        try:
            mapping = {
                int(tool): self.box._runtime_slot(slot)
                for tool, slot in state["map"].items()
            }
            if not isinstance(state["filename"], str) or any(
                not 0 <= tool <= 255
                or type(slot) is not int
                or not self.box.is_valid_slot(slot)
                for tool, slot in mapping.items()
            ):
                raise ValueError()
            tool = state["active_tool"]
            slot = self.box._runtime_slot(state["active_slot"])
            if tool is not None and (
                type(tool) is not int
                or tool not in mapping
                or type(slot) is not int
                or not self.box.is_valid_slot(slot)
            ):
                raise ValueError()
        except (KeyError, TypeError, ValueError, AttributeError):
            raise ValueError("Invalid saved Box print mapping")
        self.box._register_tools(mapping)
        self.box._install_print_map(mapping, state["filename"], "restored")
        self.active_tool, self.active_slot = tool, slot

    def select_tool(self, gcmd, tool, chute_flush_volume=None):
        flush = bool(gcmd.get_int("FLUSH", 1))
        if self.mapping_filename is None:
            return self.change(
                gcmd, tool, flush, chute_flush_volume=chute_flush_volume
            )
        if tool not in self.tool_map:
            reason = "This print has no slot chosen for T%d" % tool
            if not self._is_print_file_command():
                # A console command only reports; the print is unaffected.
                raise gcmd.error(reason)
            # An error from the file would end the print. Pause like any
            # other Box change failure and let the user choose a slot.
            self.block_resume(reason)
            self._warn(self.recovery_notice())
            self.box.pause_print()
            return False
        return self.change(
            gcmd, self.tool_map[tool], flush, logical_tool=tool,
            chute_flush_volume=chute_flush_volume,
            purge_in_prime_tower=self._file_tool_change_purges_in_tower(
                gcmd, tool
            ),
        )

    def _file_tool_change_purges_in_tower(self, gcmd, tool):
        if (not self.purge_in_prime_tower
                or self.active_tool is None or self.active_tool == tool
                or not self._parsed_is_current() or self._print_needs_prime()):
            return False
        sd = self.printer.lookup_object("virtual_sdcard")
        if (not sd.is_cmd_from_sd() or not sd.dispatch_line
                or sd.dispatch_line.strip() != gcmd.get_commandline()):
            return False
        try:
            return tool_change_has_tower_purge(
                sd.current_file.name, sd.file_position, tool
            )
        except OSError:
            logging.warning(
                "CFS could not read the purge tower moves", exc_info=True
            )
            return False

    def illuminate_filament_service(self):
        """Light manual nozzle service without overriding later user control."""
        if self.printer.lookup_object("output_pin chamber_led", None) is None:
            return
        try:
            self.gcode.run_script_from_command(
                "SET_PIN PIN=chamber_led VALUE=1")
        except self.printer.command_error:
            # A failed optional light must not prevent filament service or
            # prevent the printer from capturing a manual/fault pause.
            logging.warning("Unable to illuminate filament service",
                            exc_info=True)

    def select_slot(self, gcmd, slot, flush=True, chute_flush_volume=None):
        """Load a physical slot, whatever the print's map says."""
        return self.change(
            gcmd, slot, flush, logical_tool=self._slot_tool(slot),
            manual_load=True,
            chute_flush_volume=chute_flush_volume,
        )

    def _slot_tool(self, slot):
        """The file tool a directly selected slot stands for, if it is clear."""
        if self.mapping_filename is None:
            return None
        request = self.pending
        if (
            request is not None
            and request.target == slot
            and request.target_tool is not None
        ):
            # Finishing a failed change keeps the tool it was loading.
            return request.target_tool
        if slot == self.active_slot:
            return self.active_tool
        # Several tools can share a slot; only a single one names it.
        tools = [
            tool for tool, mapped in self.tool_map.items() if mapped == slot
        ]
        # The active tool's mapped slot, after a runout moved the tool
        # elsewhere, holds another spool: purge it as unknown.
        if len(tools) != 1 or tools[0] == self.active_tool:
            return None
        return tools[0]

    def _slot_label(self, slot, tool=None):
        """Name physical slots and, for mapped jobs, their file tools."""
        label = box_protocol.slot_label(slot, self.box.external_slot)
        return label if tool is None else "T%d (%s)" % (tool, label)

    def _loaded_label(self, slot):
        return self._slot_label(
            slot, self.active_tool if slot == self.active_slot else None
        )

    def _commit_print_tool(self, request):
        if self.mapping_filename is None:
            return
        if request.runout_recovery and request.target_tool is not None:
            self.tool_map[request.target_tool] = request.target
        self.active_tool = request.target_tool
        self.active_slot = (
            request.target if request.target_tool is not None else None
        )

    def _settle_print_tool(self, gcmd, slot, fault_generation):
        """A different file tool on the loaded slot needs its temperature."""
        temperature = self._effective_temp(slot)
        if self._is_print_paused():
            # RESUME heats to the new tool's temperature, not the paused one.
            self.pause_thermal = PauseThermalState(target=temperature)
            return
        # The head is over the print, so only wait to heat; cooling can run on.
        self._start_heat(temperature)
        self._wait_for_heat(gcmd, temperature, fault_generation)

    def prime_for_power_loss_recovery(self, gcmd, target, temperature):
        final = int(round(float(temperature)))
        if not self.box.is_valid_slot(target) or not 170 <= final <= 350:
            raise RuntimeError("Invalid power-loss prime target")
        generation = self.box.fault_generation
        self._check_abort(generation)
        live = self.box.read_live_state()
        if not self._target_ready(
            target, live
        ) or self.box.hotend_feed_pending(target):
            raise RuntimeError("Power-loss filament path is not ready")
        self.box.move_to_wastebin()
        self._start_heat(final)
        return self._prepare_filament(
            gcmd,
            target,
            target,
            allow_purge=False,
            prime_reason="power-loss recovery",
            prepared_temperature=final,
            fault_generation=generation,
            force_prime=True,
        )

    def wait_for_power_loss_recovery_temperature(self, temperature):
        final = int(round(float(temperature)))
        if not 170 <= final <= 350:
            raise RuntimeError("Invalid power-loss recovery temperature")
        generation = self.box.fault_generation
        elapsed = self._wait_for_temperature_target(final, generation)
        self._clean_after_temperature_wait(elapsed, generation, None)

    def repush_after_filament_prepare(self):
        if self.purge_retract_pending:
            self._relative_extrude(
                "cfs_restore_purge_retract",
                SNAP_RETRACT_MM,
                self.box.retract_velocity,
            )
            self.purge_retract_pending = False

    def change(
        self, gcmd, target, flush=True, within_resume=False, logical_tool=None,
        chute_flush_volume=None, purge_in_prime_tower=False,
        manual_load=False,
    ):
        if not self.box.is_valid_slot(target):
            raise gcmd.error(
                "%s is not an online CFS slot or the external spool"
                % self._slot_label(target, logical_tool)
            )
        started = self.printer.get_reactor().monotonic()
        fault_generation = self.box.fault_generation

        inherited_recovery = (
            self.pending
            if (
                self.pending
                and self.pending.target != target
                and (
                    self.pending.runout_recovery
                    or self.pending.return_position is not None
                    or self.pending.service_z is not None
                )
            )
            else None
        )

        # A reconnect may overlap a T command. Keep the file's change
        # pending for RESUME just as for an unverified live state.
        blocker = self.box.startup_blocker()
        if blocker and (within_resume or not self._is_print_file_command()):
            raise gcmd.error(blocker)
        read_error = None
        try:
            if blocker:
                raise RuntimeError(blocker)
            live = self.box.read_live_state()
            if live.loaded_slot is None:
                raise RuntimeError("The loaded filament source is unknown")
        except Exception as exc:
            if self.pending and self.pending.target == target:
                return self._operation_failed(
                    gcmd,
                    self.pending,
                    exc,
                    fault_generation,
                    raise_error=within_resume,
                )
            # The print file has moved past this command. Retain a retry
            # request and pause on any unverified state, not just conflicts.
            # A fresh console selection still reports the error directly.
            if (
                within_resume or not self._is_print_file_command()
            ):
                raise gcmd.error("Unable to read CFS state: %s" % exc)
            live, read_error = None, exc
        loaded = self.box.path_owner if live is None else live.loaded_slot

        request = (
            self.pending
            if self.pending and self.pending.target == target
            else None
        )
        fresh_change = request is None and inherited_recovery is None
        if request is None:
            print_context = (
                self._is_print_file_command() or self._is_print_active()
            )
            if inherited_recovery:
                source = inherited_recovery.source
            elif self.box.is_valid_slot(loaded):
                source = loaded
            else:
                source = self.box.last_loaded_slot
            pre_box_target = (
                inherited_recovery.pre_box_target
                if inherited_recovery
                else self._print_target(print_context)
            )
            request = ChangeRequest(
                target=target,
                source=source,
                source_tool=(
                    inherited_recovery.source_tool
                    if inherited_recovery
                    else (
                        self.active_tool
                        if source == self.active_slot
                        else None
                    )
                ),
                target_tool=(
                    inherited_recovery.target_tool
                    if within_resume and inherited_recovery
                    else logical_tool
                ),
                flush=bool(flush),
                chute_flush_volume=chute_flush_volume,
                purge_in_prime_tower=purge_in_prime_tower,
                manual_load=manual_load and fresh_change,
                print_context=(
                    inherited_recovery.print_context
                    if inherited_recovery
                    else print_context
                ),
                retracted_source=(
                    inherited_recovery.retracted_source
                    if inherited_recovery
                    else None
                ),
                extruder_released_source=(
                    inherited_recovery.extruder_released_source
                    if inherited_recovery else None
                ),
                cut_source=(
                    inherited_recovery.cut_source
                    if inherited_recovery
                    else None
                ),
                pre_box_target=pre_box_target,
                runout_recovery=(
                    inherited_recovery.runout_recovery
                    if inherited_recovery
                    else False
                ),
                return_position=(
                    inherited_recovery.return_position
                    if inherited_recovery
                    else None
                ),
                service_z=(
                    inherited_recovery.service_z
                    if inherited_recovery
                    else None
                ),
                rebase_pause=(
                    inherited_recovery.rebase_pause
                    if inherited_recovery
                    else False
                ),
            )
        elif not within_resume:
            request.target_tool = logical_tool
        self.pending = request
        request.last_error = None
        if read_error is not None:
            return self._operation_failed(
                gcmd, request, read_error, fault_generation
            )
        # Nothing loaded, or the target already: a load, whatever filament
        # the purge has to clear from the nozzle.
        # The title names what is loaded now; a retargeted failed change may
        # keep an older source for its purge.
        changing = (
            self.box.is_valid_slot(live.loaded_slot)
            and live.loaded_slot != target
        )
        if request.kind == "runout":
            shown, shown_tool = request.source, request.source_tool
        elif changing:
            shown = live.loaded_slot
            shown_tool = (
                request.source_tool
                if live.loaded_slot == request.source
                else (
                    self.active_tool
                    if live.loaded_slot == self.active_slot
                    else None
                )
            )
        else:
            shown, shown_tool = None, None
        if manual_load:
            self.illuminate_filament_service()
        self._op_start(
            (
                request.kind
                if request.kind == "runout"
                else "change" if changing else "load"
            ),
            shown,
            target,
            self._change_plan(request, live),
            shown_tool,
            request.target_tool,
        )

        target_label = self._slot_label(target, request.target_tool)
        if live.loaded_slot != target:
            if self.box.is_valid_slot(live.loaded_slot):
                self._info(
                    gcmd,
                    "Changing filament from %s to %s."
                    % (self._loaded_label(live.loaded_slot), target_label),
                )
            else:
                self._info(gcmd, "Loading filament from %s." % target_label)

        noop_reported = False
        if live.loaded_slot == target and request.kind == "runout":
            self._info(gcmd, "Preparing %s" % target_label)

        try:
            self._check_abort(fault_generation)
            if within_resume:
                self._close_accepted_external_prompt(request, live)
            if request.kind == "runout":
                if request.runout_recovery:
                    if request.last_step != "restore":
                        self._move_to_wastebin(request)
                        self._execute_runout(
                            gcmd, request, live, fault_generation
                        )
                        request.last_step = "restore"
                    self._finish_runout(request)
                else:
                    self._restore_pre_box_target(request)
            else:
                noop_reported = self._execute(
                    gcmd, request, live, fault_generation, fresh_change,
                    within_resume=within_resume,
                )
                if request.runout_recovery:
                    request.last_step = "restore"
                    self._finish_runout(request)
                else:
                    self._return_from_service(request)
                    if request.print_context and not self._is_print_paused():
                        self.repush_after_filament_prepare()
            self._check_abort(fault_generation)
        except UserStep as step:
            return self._stop_for_user(
                gcmd, request, step, raise_error=within_resume
            )
        except Exception as exc:
            return self._operation_failed(
                gcmd, request, exc, fault_generation, raise_error=within_resume
            )

        self._op_end()
        self._commit_print_tool(request)
        request.runout_recovery = False
        self.pending = None
        self.resume_prepared = bool(request.prepared_filament)
        if (
            (request.source != request.target
             or (request.target_tool is not None
                 and request.source_tool != request.target_tool))
            and request.settled_temperature is not None
            and self._is_print_paused()
        ):
            # RESUME continues at the new filament's temperature.
            self.pause_thermal = PauseThermalState(
                target=request.settled_temperature
            )
        self.clear_resume_recovery()
        if not request.print_context and request.flush:
            self.gcode.run_script_from_command("M104 S0")
        if not noop_reported:
            self._info(
                gcmd,
                "%s is ready (%.1f seconds)."
                % (
                    target_label,
                    self.printer.get_reactor().monotonic() - started,
                ),
            )
        return True

    def unload(
        self, gcmd, manual=False, cfs_only=False, expected_slot=None,
        cool_nozzle=True, partial_recovery_slot=None, user_service=True,
    ):
        """Complete user-facing unload for physical or external filament.

        cfs_only leaves anything not fed from a CFS slot alone.
        """
        fault_generation = self.box.fault_generation
        try:
            live = self.box.read_live_state()
        except Exception as exc:
            raise gcmd.error(
                box_protocol.format_failed("Unload", exc)
            )
        if (partial_recovery_slot is not None and
                not self.box._partial_unload_path(live, partial_recovery_slot)):
            raise gcmd.error("CFS partial path changed. Check the filament "
                             "and try again.")
        if live.loaded_slot is None:
            raise gcmd.error("The loaded filament source is unknown")
        if expected_slot is not None and live.loaded_slot != expected_slot:
            raise gcmd.error("Loaded slot changed before unload")
        if live.loaded_slot < 0 and live.filament_detected is False:
            self.box.enable_filament_sensor()
            self.box.clear_hotend_feed_pending()
            self._clear_active_spool(self.box.last_loaded_slot)
            self._info(gcmd, "No filament is loaded")
            return

        physical = self.box.is_physical_slot(live.loaded_slot)
        if manual and not physical:
            raise gcmd.error(
                "BOX_UNLOAD MANUAL=1 requires a physical CFS slot"
            )
        if cfs_only and not physical:
            logging.info(
                "box: BOX_UNLOAD CFS_ONLY=1 skipped: loaded_slot=%s, "
                "filament_detected=%s",
                live.loaded_slot,
                live.filament_detected,
            )
            return
        if live.filament_detected is None:
            raise gcmd.error(
                "Printhead filament sensor state is unavailable"
            )
        if user_service:
            self.illuminate_filament_service()
        self._op_start(
            "unload",
            live.loaded_slot,
            None,
            self._unload_plan(
                live,
                physical,
                physical and self.box.tail_loaded(live, note=False),
                manual,
            ),
        )
        heater_used = False
        wipe_after_unload = False
        self.pause_retract = None
        self.purge_retract_pending = False
        if partial_recovery_slot is None:
            self._remember_hotend_filament(live.loaded_slot)
        sensor = self.box.printhead_sensor_off() if physical else nullcontext()
        with sensor:
            try:
                self._check_abort(fault_generation)
                label = self.box.slot_label(
                    live.loaded_slot if physical else self.box.external_slot)
                self._info(gcmd, "Unloading filament from %s." % label)
                if physical:
                    source = live.loaded_slot
                    if (partial_recovery_slot is None
                            and self.box.tail_loaded(live)):
                        # The CFS cannot pull a tail back: purge it out, or
                        # with MANUAL=1 release it for the user to pull out.
                        heater_used = True
                        if manual:
                            self._unload_external(
                                gcmd, fault_generation, source=source
                            )
                        else:
                            self._eject_tail(
                                gcmd, None, source, fault_generation
                            )
                    elif manual or partial_recovery_slot is not None:
                        # A startup fault recovery can only retract the CFS
                        # path, never become a hot unload on changed sensor.
                        self._op_step("unload")
                        self.box.physical_unload(
                            allow_extruder_retract=(
                                partial_recovery_slot is None),
                            fault_generation=fault_generation,
                            partial_recovery_slot=partial_recovery_slot,
                        )
                    else:
                        heater_used = live.filament_detected is not False
                        request = ChangeRequest(
                            target=None, source=source, flush=False,
                            print_context=False,
                        )
                        self._unload_physical(
                            gcmd, request, live, fault_generation
                        )
                        wipe_after_unload = (
                            heater_used and not self._is_print_active()
                        )
                    self._clear_active_spool(source)
                else:
                    # CFS empty plus a detected sensor is the external path.
                    heater_used = True
                    wipe_after_unload = self._unload_external(
                        gcmd, fault_generation
                    ) and not self._is_print_active()

                self._check_abort(fault_generation)
                if heater_used and cool_nozzle:
                    self.gcode.run_script_from_command("M104 S0")
                if wipe_after_unload:
                    self.box.nozzle_clean()
                    self._check_abort(fault_generation)
                self._op_end()
                self._info(
                    gcmd,
                    "Filament unloaded."
                    + (" The nozzle heater is off."
                       if heater_used and cool_nozzle else ""),
                )
            except Exception as exc:
                self._op_end()
                message = box_protocol.format_failed("Unload", exc)
                if heater_used and cool_nozzle:
                    self.gcode.run_script_from_command("M104 S0")
                    message = "%s. Nozzle heater off." % message.rstrip(".")
                raise gcmd.error(message)

    def runout(self, gcmd):
        fault_generation = self.box.fault_generation
        external = self.box.last_loaded_slot == self.box.external_slot
        slot = self._runout_slot()
        ran_out = (
            "%s ran out" % self._slot_label(slot)
            if self.box.is_valid_slot(slot)
            else "Filament ran out at the printhead"
        )
        if not external and not any(
                self.box._box_online(address) for address in self.box.drivers):
            # Without an identified external path or an online CFS, do not
            # attempt any runout feed. Keep the existing recovery owner.
            return self._pause_runout(
                gcmd, "Filament ran out; no online CFS source is available",
                feed_tail=False)
        recovery = None
        if self.box.runout_swap_enabled:
            try:
                recovery = self.box.runout_recovery()
            except Exception as exc:
                return self._pause_runout(
                    gcmd,
                    "%s, and the CFS could not be read: %s" % (ran_out, exc),
                    feed_tail=False,
                )
        if self.box.runout_active:
            # Said earlier that the spool ended; this is its tail ending.
            self._info(gcmd, "The leftover filament is used up.")
        if external and (
            recovery is None
            or (not recovery.get("recoverable") and not self.box.runout_active)
        ):
            self._remember_hotend_filament(self.box.external_slot)
            self._clear_active_spool(self.box.external_slot)
            return self._pause_runout(gcmd, ran_out)
        if recovery is None:
            return self._pause_runout(gcmd, ran_out)
        if not recovery.get("recoverable"):
            return self._pause_runout(gcmd, recovery.get("reason", ran_out))

        source = recovery["loaded_slot"]
        target = recovery["target_slot"]
        request = ChangeRequest(
            target=target,
            source=source,
            flush=True,
            print_context=True,
            kind="runout",
            source_tool=self.active_tool,
            target_tool=self.active_tool,
            retracted_source=source,
            cut_source=source,
            pre_box_target=self._extruder_target(),
            replacement_identity=recovery["replacement_identity"],
        )
        self._info(
            gcmd,
            "Auto runout swap: %s -> %s"
            % (self._slot_label(source), self._slot_label(target)),
        )
        request.runout_recovery = True
        self.pending = request
        self._op_start(
            "runout",
            source,
            target,
            ["unload", "load", "purge", "return"],
            self.active_tool,
            self.active_tool,
        )
        wiped = False
        try:
            self._capture_service_origin(request)
            # The runout helper wipes in XY. Establish the print clearance
            # before it can move toward the chute.
            self._enter_service(request)
            wiped = self._runout_retract_wipe()
            self._move_to_wastebin(request)
            self._check_abort(fault_generation)
            self._feed_runout_tail(
                gcmd, EXTERNAL_FEED_MM + (RUNOUT_RETRACT_MM if wiped else 0.0)
            )
            self._check_abort(fault_generation)
            self._execute_runout(
                gcmd, request, self.box.read_live_state(), fault_generation
            )
            request.last_step = "restore"
            self._finish_runout(request)
            self._check_abort(fault_generation)
        except Exception as exc:
            if not self.pause_resume.cancel_request_pending:
                self._restore_pre_box_target(request)
            try:
                return self._pause_runout(
                    gcmd,
                    box_protocol.format_failed(
                        "Runout swap to %s" % self._slot_label(target), exc
                    ),
                    feed_tail=False,
                    skip_retract_wipe=wiped,
                    action=RETRY_ACTION,
                )
            finally:
                self._op_stop("failed")

        self._op_end()
        self._commit_print_tool(request)
        request.runout_recovery = False
        self.pending = None
        self.clear_resume_recovery()
        self._info(
            gcmd,
            "Auto runout swap complete: %s active" % self._slot_label(target),
        )
        return True

    def parse_flush_volumes(self, gcmd):
        self._clear_parsed_data()
        sd = self.printer.lookup_object("virtual_sdcard")
        path = sd.get_status(self.printer.get_reactor().monotonic()).get(
            "file_path"
        )
        if not path:
            raise gcmd.error("No file currently loaded")
        try:
            metadata = read_metadata(path)
        except OSError as exc:
            raise gcmd.error("Failed to read gcode file: %s" % exc)
        if metadata["stock_cfs_commands"] and not self.box.has_stock_cfs_macro:
            raise gcmd.error(STOCK_CFS_ERROR)

        for warning in metadata["metadata_warnings"]:
            self._info(gcmd, "Slicer metadata: " + warning)

        self.print_tools = {t["tool"]: t for t in metadata["tools"]}
        self.matrix = metadata["matrix"]
        self.purge_in_prime_tower = metadata["purge_in_prime_tower"]
        self.temp_print = metadata["temp_print"]
        self.temp_initial_layer = metadata["temp_initial_layer"]
        self.filament_max_volumetric_speed = metadata[
            "filament_max_volumetric_speed"
        ]
        self.parsed_epoch = self._print_epoch()
        source = gcmd.get("SOURCE", "AUTO").upper()
        if source not in ("AUTO", "EXTERNAL", "CFS"):
            raise gcmd.error("FILAMENT_SOURCE must be AUTO, EXTERNAL, or CFS")
        if not self.box.drivers_ready:
            raise gcmd.error("Wait for CFS discovery before starting the print")
        use_external = source == "EXTERNAL"
        if source == "AUTO" and self.mapping_filename is None:
            try:
                use_external = not self.box.drivers or (
                    self.box.read_live_state().loaded_slot
                    == self.box.external_slot
                )
            except box_protocol.BoxError as exc:
                raise gcmd.error(
                    "The print did not start because the loaded "
                    "filament could not be checked: %s" % exc
                )
        if source == "CFS" and not self.box.drivers:
            raise gcmd.error("No CFS was discovered for this print")
        if use_external:
            # An explicit external selection overrides the usual CFS map.
            # AUTO uses the live rear-spool path only when the job has no map.
            # The tool IDs describe colors even when every color uses one
            # physical spool holder. Register the K2's sixteen logical tools
            # even when the slicer omitted its filament usage metadata.
            tools = (
                {item["tool"] for item in metadata["tools"]} or set(range(16))
            )
            mapping = dict.fromkeys(tools, self.box.external_slot)
            self.box._register_tools(mapping)
            self.box._install_print_map(
                mapping, os.path.relpath(path, sd.sdcard_dirname)
            )
        if self.matrix is None:
            self._info(
                gcmd, "No usable flush_volumes_matrix; using fallback purge"
            )
        else:
            size = len(self.matrix)
            self._info(
                gcmd, "Flush volumes: parsed %dx%d matrix" % (size, size)
            )

    def debug_status(self):
        request = self.pending
        return {
            "pending": (
                None
                if request is None
                else {
                    "target": request.target,
                    "source": request.source,
                    "kind": request.kind,
                    "flush": request.flush,
                    "retracted_source": request.retracted_source,
                    "cut_source": request.cut_source,
                    "extruder_released_source": (
                        request.extruder_released_source),
                    "flush_done": request.flush_done,
                    "prepared_filament": request.prepared_filament,
                    "pre_box_target": request.pre_box_target,
                    "runout_recovery": request.runout_recovery,
                    "last_step": request.last_step,
                    "last_error": request.last_error,
                }
            ),
            "parsed_flush_current": self._parsed_is_current(),
            "last_purge_length": self.last_purge_length,
            "prepared_epoch": self.prepared_epoch,
            "pause_thermal": self.pause_thermal_status(),
            "resume_prepared": self.resume_prepared,
            "resume_recovery": self.recovery_status(),
        }

    # ------------------------------------------------------------------
    # Operation progress (printer.box.operation)
    # ------------------------------------------------------------------

    def operation_status(self, eventtime):
        operation = self.operation
        return None if operation is None else operation.status(eventtime)

    def running_operation(self):
        operation = self.operation
        if operation is None or operation.state != "running":
            return None
        return operation

    def _op_start(
        self, kind, source, target, steps, source_tool=None, target_tool=None
    ):
        self.operation = Operation(
            self.printer.get_reactor(),
            kind,
            source if self.box.is_valid_slot(source) else None,
            target if self.box.is_valid_slot(target) else None,
            source_tool,
            target_tool,
            steps,
        )

    def _op_step(self, name, temperature=None, total_mm=None):
        operation = self.running_operation()
        if operation is not None:
            operation.step(name, temperature=temperature, total_mm=total_mm)

    def op_progress(self, done_mm, total_mm=None, estimated=False):
        operation = self.running_operation()
        if operation is not None:
            operation.progress(done_mm, total_mm, estimated)

    def _op_moving(self, done_mm, until_mm, rate, estimated=False):
        """An extruder move at rate mm/s, which the speed override scales."""
        operation = self.running_operation()
        if operation is None:
            return
        try:
            factor = float(
                self.printer.lookup_object("gcode_move")
                .get_status(self.printer.get_reactor().monotonic())
                .get("speed_factor", 1.0)
            )
        except Exception:
            factor = 1.0
        operation.moving(
            done_mm,
            until_mm,
            rate * (factor if factor > 0 else 1.0),
            estimated,
        )

    def _op_stop(self, state):
        """The print paused: keep the steps on show with what it needs."""
        operation = self.running_operation()
        if operation is not None:
            operation.stop(state, self.recovery_instruction())

    def _op_end(self):
        self.operation = None

    def _needs_external_feed(self, request, live):
        # The sensor is upstream of the gears. On an external-only printer
        # an explicit Load can capture filament already touching the sensor.
        # At print start avoid an extra feed for a path present on reboot.
        return (
            request.target == self.box.external_slot
            and (not self.box.drivers or self.external_start_pending)
            and live.loaded_slot == request.target
            and live.filament_detected
            and request.flush
            and not self.external_confirmed
            and not self.box.hotend_feed_pending(request.target)
            and (not request.print_context or self.external_seen_empty)
        )

    def _change_plan(self, request, live):
        target = request.target
        loaded = live.loaded_slot
        steps = []
        if loaded != target:
            if self.box.is_physical_slot(loaded):
                if request.kind == "runout" or live.filament_detected is False:
                    steps.append("unload")
                elif self.box.tail_loaded(live, note=False):
                    steps += ["heat", "unload"]
                else:
                    steps += ["heat", "cut", "unload"]
            elif loaded == self.box.external_slot:
                steps += ["heat", "cut", "pull"]
        # The new filament may need it hotter than the unload did, or the
        # nozzle may be cold with nothing to unload.
        source = loaded if self.box.is_valid_slot(loaded) else request.source
        purging = self._will_purge(request, source, target)
        load_temperature = self._flush_temperature(source, target, request)
        if "heat" in steps:
            load_heat = (
                load_temperature > self._purge_temperature(
                    source, None, request
                ) + TEMP_TOLERANCE
            )
        else:
            load_heat = self._nozzle_below(load_temperature)
        if loaded != target or self._needs_external_feed(request, live):
            if target == self.box.external_slot:
                if load_heat:
                    # The External feed waits for a hot nozzle first.
                    steps.append("heat")
                    load_heat = False
                steps.append("insert")
            steps.append("load")
        if request.flush:
            if (request.print_context and request.kind != "runout"
                    and not purging):
                steps.extend(("temperature", "purge"))
            else:
                if load_heat:
                    steps.append("heat")
                steps.append("purge")
                if request.print_context and request.kind != "runout":
                    steps.append("temperature")
        if request.print_context and not self._is_print_paused():
            steps.append("return")
        return steps

    def _nozzle_below(self, temperature, *, if_unknown=False):
        try:
            heater = self.printer.lookup_object("heaters").lookup_heater(
                "extruder"
            )
            current, _target = heater.get_temp(
                self.printer.get_reactor().monotonic()
            )
        except Exception:
            return if_unknown
        if not math.isfinite(current):
            return if_unknown
        return current < temperature - TEMP_TOLERANCE

    @staticmethod
    def _unload_plan(live, physical, tail, manual):
        if not physical:
            return ["heat", "cut", "pull"]
        if tail:
            return ["heat", "cut", "pull"] if manual else ["heat", "unload"]
        if manual or live.filament_detected is False:
            return ["unload"]
        return ["heat", "cut", "unload"]

    def block_resume(self, reason, target=None, automatic=None, action=None,
                     expected_attendance=False):
        request = self.pending
        if request is not None and request.print_context:
            target = request.target
            if automatic is None:
                automatic = True
        else:
            automatic = bool(automatic)
        if request is not None and request.print_context:
            self._begin_pause_thermal(request.pre_box_target)
        elif self._is_print_active():
            self._begin_pause_thermal(None)
        self.resume_prepared = False
        if action is None:
            action = (
                RETRY_ACTION
                if automatic and target is not None
                else LOAD_SLOT_ACTION
            )
        self.resume_recovery = ResumeRecovery(
            target=target,
            reason=str(reason),
            automatic=bool(automatic),
            action=action,
            expected_attendance=expected_attendance,
        )

    def clear_resume_recovery(self):
        self.resume_recovery = None
        self._close_filament_prompt()
        if self.operation is not None and self.operation.state != "running":
            self.operation = None

    def _close_filament_prompt(self):
        if self.filament_prompt_open:
            self.filament_prompt_open = None
            self.startup_service_temperature = None
            self.startup_service_target_applied = None
            self.gcode.respond_raw("// action:prompt_end")

    def reset_print_recovery(self, *args):
        # Abandoning a preflight selection is not CANCEL_PRINT (the file
        # never started). Undo its manual heat adjustment, but do not move
        # the unstarted printer or resurrect a heater after an error.
        prompt = self.filament_prompt_open
        if isinstance(prompt, dict) and prompt.get("start"):
            target = getattr(self, "startup_service_temperature", None)
            applied = getattr(self, "startup_service_target_applied", None)
            if (type(target) in (int, float) and math.isfinite(target)
                    and target >= 0 and applied is not None
                    and applied != target):
                stats = self.printer.lookup_object("print_stats", None)
                if (stats is not None and stats.state == "standby"
                        and not self.printer.is_shutdown()
                        and self._extruder_target() == applied):
                    self.gcode.run_script_from_command("M104 S%g" % target)
        self.reset_print_mapping()
        self.operation = None
        self.pending = None
        self.resume_prepared = False
        self.pause_service_needs_clean = False
        self.clear_resume_recovery()
        self.pause_thermal = None

    def recovery_status(self, *, suppress_expected_attendance=False):
        recovery = self.resume_recovery
        request = self.pending
        prompt = self.filament_prompt_open
        # The normal print tool change already has a native user dialog.
        # Only the healthy public box status suppresses its duplicated error.
        # Internal recovery, retry guards and fault reports stay unchanged.
        expected = (
            suppress_expected_attendance and recovery is not None
            and recovery.expected_attendance and request is not None
            and request.target == recovery.target
            and request.last_step == "attendance"
            and prompt and prompt["kind"] == "change" and not prompt["start"]
            and self.operation is not None
            and self.operation.state == "waiting"
            and self._is_print_paused()
            and not self.pause_resume.cancel_request_pending
        )
        if recovery is None or expected:
            return {
                "blocked": False,
                "automatic": False,
                "target": None,
                "step": None,
                "reason": None,
            }
        request_matches = (
            request is not None and request.target == recovery.target
        )
        return {
            "blocked": True,
            "automatic": recovery.automatic,
            "target": recovery.target,
            "step": request.last_step if request_matches else None,
            "reason": recovery.reason,
        }

    def pause_thermal_status(self):
        state = self.pause_thermal
        return {
            "active": state is not None,
            "resume_temperature": None if state is None else state.target,
        }

    def capture_pause(self, _gcmd=None):
        self.illuminate_filament_service()
        self.pause_retract = None
        self.pause_prime_completed = False
        self.pause_service_needs_clean = False
        self._begin_pause_thermal(None)
        # Only filament prepared during this pause may skip the resume prime.
        self.resume_prepared = False

    def record_pause_retract(self, gcmd):
        self.pause_retract = gcmd.get_float("LENGTH", minval=0.0, maxval=5.0)

    def prepare_resume(self, gcmd):
        """Finish Box recovery, then heat and prime at the wastebin.

        The head stays off the print; RESUME_BASE makes the only trip back.
        """
        # Whatever the recovery says, nothing feeds while the path is unknown.
        self._refuse_path_conflict(gcmd)
        self._resume_sensor_state(gcmd)
        self.resume_check(gcmd, retry=True)
        self._refuse_path_conflict(gcmd)
        slot = self.box.last_loaded_slot
        if not self.box.is_valid_slot(slot):
            raise gcmd.error(
                "No loaded slot is known. " + LOAD_SLOT_ACTION
            )
        detected = self._require_resume_filament(gcmd, slot)
        generation = self.box.fault_generation
        temperature = self._resume_temperature(slot)
        # A newly fed path still needs its hotend feed and prime. A change
        # already prepared at the chute only needs its snap retract restored
        # after RESUME_BASE returns to the print.
        full_prime = self.box.hotend_feed_pending(slot) or (
            (not self.resume_prepared and self.pause_retract is None)
        )
        short_prime = (
            not full_prime and not self.resume_prepared
            and detected is not False and self.pause_retract is not None
        )
        clean_only = False
        if not full_prime and not short_prime:
            x, y = self.box._zone().service_position()[:2]
            at_wastebin = (abs(x - self.box.wastebin_x) < 0.01
                           and abs(y - self.box.wastebin_y) < 0.01)
            clean_only = self.pause_service_needs_clean or not at_wastebin
        self._op_start(
            "resume",
            None,
            slot,
            ["temperature", "purge"] if full_prime or short_prime or clean_only
            else ["temperature"],
            target_tool=self.active_tool if slot == self.active_slot else None,
        )
        try:
            if full_prime or short_prime or clean_only:
                move = self.printer.lookup_object("gcode_move")
                saved = move.saved_states[
                    "PAUSE_STATE"
                ]["last_position"]
                if move.last_position[2] <= saved[2]:
                    raise gcmd.error("Lift clear of the print before priming")
                self.box.move_to_wastebin()
            self._op_step("temperature", temperature=temperature)
            elapsed = self._wait_for_temperature_target(
                temperature, generation
            )
            self._refuse_path_conflict(gcmd)
            self._require_resume_filament(gcmd, slot)
            if full_prime:
                self._prepare_filament(
                    gcmd,
                    slot,
                    slot,
                    allow_purge=False,
                    prime_reason="resume",
                    prepared_temperature=temperature,
                    fault_generation=generation,
                    force_prime=True,
                )
            elif short_prime:
                self._prime_after_pause(gcmd, generation)
            elif clean_only:
                self._op_step("purge")
                self._check_abort(generation)
                self.box.nozzle_clean()
                self._check_abort(generation)
            else:
                x, y = self.box._zone().service_position()[:2]
                if (abs(x - self.box.wastebin_x) < 0.01
                        and abs(y - self.box.wastebin_y) < 0.01):
                    self._clean_after_temperature_wait(
                        elapsed, generation, None)
            conflict = self.box.path_conflict
            if conflict is not None:
                # Came back while heating: cool down like any failure here.
                raise RuntimeError(conflict[1])
            self._require_resume_filament(gcmd, slot)
            self.pause_service_needs_clean = False
        except Exception as exc:
            message = "RESUME preparation failed: %s" % exc
            # The print stays paused: keep the steps up with what failed.
            operation = self.running_operation()
            if operation is not None:
                operation.stop("failed", message)
            self.gcode.run_script_from_command(
                "M104 S%g" % self.box.pause_standby_temperature
            )
            raise gcmd.error(message)
        self._op_end()
        self.resume_check(gcmd)

    def _resume_sensor_state(self, gcmd):
        try:
            detected = self.box.filament_detected()
        except Exception as exc:
            raise gcmd.error(str(exc))
        if detected is None:
            raise gcmd.error("Printhead filament sensor is unavailable")
        return detected

    def _require_resume_filament(self, gcmd, slot):
        detected = self._resume_sensor_state(gcmd)
        if detected is False and slot == self.box.external_slot:
            raise gcmd.error(
                "No filament detected. Load the external spool, then resume."
            )
        if detected is False and not self.box.runout_defer_active:
            # Unloaded during the pause: which slot comes next is the
            # user's choice. A runout still waiting to be handled is not
            # that; it swaps or pauses once the print moves again.
            raise gcmd.error(
                "No filament is loaded. " + LOAD_SLOT_ACTION
            )
        return detected

    def _prime_after_pause(self, gcmd, fault_generation):
        self._check_abort(fault_generation)
        if not self.box.filament_detected():
            raise gcmd.error("No filament is loaded. " + LOAD_SLOT_ACTION)
        self._op_step("purge")
        if not self.pause_prime_completed:
            distance = self.pause_retract + self.box.pause_resume_prime_length
            if distance > 0.0:
                self._relative_extrude(
                    "cfs_prime_after_pause", distance,
                    self.box.pause_retract_speed,
                )
            self.pause_retract = 0.0
            self.pause_prime_completed = True
        self._check_abort(fault_generation)
        self.box.nozzle_clean()
        self._check_abort(fault_generation)

    def _refuse_path_conflict(self, gcmd):
        conflict = self.box.path_conflict
        if conflict is not None:
            raise gcmd.error("%s Then resume." % conflict[1])

    def _resume_temperature(self, slot):
        target = self.pause_resume_temperature()
        if target is not None and target > 0:
            return target
        return self._effective_temp(slot)

    def complete_pause_resume(self, _gcmd=None):
        self.repush_after_filament_prepare()
        self.pause_thermal = None
        self.resume_prepared = False

    def pause_resume_temperature(self):
        state = self.pause_thermal
        return None if state is None else state.target

    def _begin_pause_thermal(self, target):
        if self.pause_thermal is not None:
            return
        if target is None:
            target = self._extruder_target()
        try:
            target = None if target is None else float(target)
        except (TypeError, ValueError):
            target = None
        self.pause_thermal = PauseThermalState(target=target)

    def resume_check(self, gcmd, retry=False):
        recovery = self.resume_recovery
        if recovery is None:
            return True
        prompt = self.filament_prompt_open
        if prompt and not self.prompt_status(
                self.box.filament_detected())["ready"]:
            raise gcmd.error(prompt["detail"])
        if not retry or not recovery.automatic or recovery.target is None:
            raise gcmd.error(self.recovery_instruction())
        if not self._is_print_paused():
            raise gcmd.error(
                "Pause the print before running filament recovery.")

        # The sensor must be clear for the pull, then occupied after CFS load.
        if (self.filament_prompt_open
                and self.filament_prompt_open["kind"] == "pull"):
            self._close_filament_prompt()
        self.resume_prepared = False
        request = self.pending
        if request is None and recovery.target == self.box.external_slot:
            request = ChangeRequest(
                target=recovery.target,
                source=self.box.last_loaded_slot,
                source_tool=self.active_tool,
                target_tool=self.active_tool,
                flush=True,
                print_context=True,
                last_step="attendance",
                pre_box_target=self.pause_resume_temperature(),
            )
            self.pending = request
        flush = (
            request.flush
            if request is not None and request.target == recovery.target
            else True
        )
        self._info(gcmd, "Retrying %s" % self._slot_label(recovery.target))
        # A retry of the active slot keeps its file tool's temperature and
        # purge.
        logical_tool = (
            self.active_tool if recovery.target == self.active_slot else None
        )
        try:
            if not self.change(
                gcmd,
                recovery.target,
                flush=flush,
                within_resume=True,
                logical_tool=logical_tool,
            ):
                raise gcmd.error(self.recovery_instruction())
        except Exception:
            if not self.pause_resume.cancel_request_pending:
                self.gcode.run_script_from_command(
                    "M104 S%g" % self.box.pause_standby_temperature
                )
                self._restore_external_attendance(prompt, recovery.target)
            raise
        return True

    def _close_accepted_external_prompt(self, request, live):
        # The resume owner has begun the operation with a fresh sensor
        # snapshot. Heating and loading now own their operation status.
        prompt = self.filament_prompt_open
        if (request.target == self.box.external_slot and prompt
                and not prompt["start"] and prompt["kind"] in (
                    "insert", "change")
                and self.prompt_status(live.filament_detected)["ready"]):
            self._close_filament_prompt()

    def _restore_external_attendance(self, previous, target):
        # Do not restore an obsolete insert request on an unrelated failure.
        # If the sensor is unavailable, preserve the original retry error.
        request = self.pending
        if (not previous or previous["start"]
                or previous["kind"] not in ("insert", "change")
                or target != self.box.external_slot
                or self.filament_prompt_open or self.resume_recovery is None
                or request is None or request.target != target):
            return
        detected, error = self.box.get_filament_sensor_state()
        if error:
            return
        if detected is False:
            self._show_filament_prompt(request, "insert")
        elif detected is True and self.external_released:
            self._show_filament_prompt(request, "change")

    def recovery_instruction(self):
        """Why RESUME is refused, and what it needs first."""
        return "%s %s" % self._recovery_text()

    def recovery_notice(self):
        """Emit the actual recovery error once, without a second notice."""
        reason, _action = self._recovery_text()
        return " ".join(reason.splitlines())

    def _recovery_text(self):
        recovery = self.resume_recovery
        if recovery is None:
            return "Filament recovery is incomplete.", LOAD_SLOT_ACTION
        reason = recovery.reason.rstrip()
        if reason[-1:] not in (".", "!", "?", "]"):
            reason += "."
        return reason, recovery.action

    # ------------------------------------------------------------------
    # Unified execution
    # ------------------------------------------------------------------

    def _execute(self, gcmd, request, live, fault_generation, fresh_change,
                 *, within_resume=False):
        self._check_abort(fault_generation)
        target = request.target
        source = request.source
        prepared_temperature = None
        external_tool_change = (
            request.print_context
            and source == target == self.box.external_slot
            and request.source_tool is not None
            and request.target_tool is not None
            and request.source_tool != request.target_tool
        )
        if external_tool_change and request.last_step not in (
            "load", "flush", "final_temperature", "return"
        ):
            self._capture_service_origin(request)
            if request.last_step != "attendance":
                self.pause_retract = None
                if live.filament_detected:
                    self._release_external(gcmd, request, fault_generation)
                    if not self.box.filament_detected():
                        self.external_released = False
                request.last_step = "attendance"
                self._op_step("insert")
                raise UserStep(
                    "Change the spool for T%d" % request.target_tool,
                    CHANGE_EXTERNAL_ACTION,
                    release_extruder=True,
                    prompt_kind="change",
                    expected_attendance=(
                        request.kind == "normal"
                        and not request.runout_recovery),
                )
            if self.external_released or not live.filament_detected:
                raise UserStep(
                    "The external spool change is incomplete",
                    CHANGE_EXTERNAL_ACTION,
                    release_extruder=True,
                    prompt_kind="change",
                )
        ready = self._target_ready(target, live)
        # Sensed External filament still has to be fed in: just inserted
        # for this change, or released earlier and never pulled out.
        external_capture = (
            target == self.box.external_slot
            and ready
            and (
                self.external_released
                or self._needs_external_feed(request, live)
                or (
                    request.last_step in ("attendance", "load")
                    and not self.box.hotend_feed_pending(target)
                )
            )
        )
        needs_preparation = request.flush and (
            (request.runout_recovery and not request.flush_done)
            or (request.chute_flush_volume is not None
                and request.chute_flush_volume > 0.0)
            or self.box.hotend_feed_pending(target)
            or self._print_needs_prime()
            or self._same_slot_material_changed(source, target)
        )
        retrying_finish = request.last_step in ("flush", "final_temperature")
        already_prepared = (
            ready
            and not external_capture
            and not needs_preparation
            and not retrying_finish
        )
        report_noop = fresh_change and already_prepared
        if live.loaded_slot == target:
            message = (
                "%s already loaded and primed"
                if report_noop
                else "Preparing %s"
            )
            self._info(
                gcmd, message % self._slot_label(target, request.target_tool)
            )
        if already_prepared:
            self._check_abort(fault_generation)
            (
                self.box.activate_tracking(target, prepared_source=True)
                if self.box.is_physical_slot(target)
                else None
            )
            self._commit_loaded_slot(target)
            if (
                self.mapping_filename is not None
                and request.target_tool != request.source_tool
                and request.flush
            ):
                self._settle_print_tool(gcmd, target, fault_generation)
            return report_noop

        self._capture_service_origin(request)

        if live.loaded_slot != target:
            self.pause_retract = None
            if self.box.is_physical_slot(live.loaded_slot):
                source = live.loaded_slot
                request.source = source
                self._unload_physical(
                    gcmd, request, live, fault_generation,
                    direct_cut=(
                        fresh_change and not within_resume
                        and request.print_context and self._is_print_active()
                        and self.box.is_physical_slot(target)
                        and self._is_print_file_command()
                        and not self._is_print_paused()
                    ),
                )
            elif live.loaded_slot == self.box.external_slot:
                source = self.box.external_slot
                request.source = source
                self._release_external(gcmd, request, fault_generation)
                # Only the user can take it out, and only they know when
                # the printhead is ready for the next filament.
                request.last_step = "attendance"
                self._op_step("pull")
                raise UserStep(
                    "%s is next"
                    % self._slot_label(target, request.target_tool),
                    PULL_EXTERNAL_ACTION,
                    "Pull the External filament out, then load %s."
                    % self._slot_label(target),
                    release_extruder=True,
                    prompt_kind="pull",
                )

            live = self.box.read_live_state()
            self._check_abort(fault_generation)
            if live.loaded_slot not in (-1, target):
                raise RuntimeError(
                    "Unexpected loaded %s after unload"
                    % self._slot_label(live.loaded_slot)
                )

        if not self._target_ready(target, live) or external_capture:
            resume_attendance = (within_resume and request.print_context
                                 and request.last_step == "attendance"
                                 and target == self.box.external_slot
                                 and live.filament_detected is True)
            request.last_step = "load"
            if self.box.is_physical_slot(target):
                self._op_step("load")
                if request.flush:
                    prepared_temperature = self._prepare_hotend(
                        source, target, fault_generation, request
                    )
                self.box.physical_load(
                    target, fault_generation=fault_generation
                )
                prepared_temperature = self._reheat_after_load(
                    source, target, prepared_temperature, request
                )
            else:
                if request.print_context and not live.filament_detected:
                    request.last_step = "attendance"
                    self._op_step("insert")
                    raise UserStep(
                        (
                            "The External spool has no filament"
                            if source == self.box.external_slot
                            else "The External spool is next"
                        ),
                        INSERT_EXTERNAL_ACTION,
                        prompt_kind="insert",
                    )
                prepared_temperature = self._load_external(
                    gcmd, source, fault_generation, request,
                    resume_attendance=resume_attendance,
                )
            live = self.box.read_live_state()
            self._check_abort(fault_generation)
            if not self._target_ready(target, live):
                raise RuntimeError(
                    "%s load completed without verified final state"
                    % self._slot_label(target)
                )

        self._check_abort(fault_generation)
        self._commit_loaded_slot(target)
        if request.flush and not request.flush_done:
            request.last_step = "flush"
            # The purge's fan guard stays open until the final temperature
            # wait, so the last snap's fan runs straight into a cooldown.
            with ExitStack() as purge_fan:
                purging = self._will_purge(request, source, target)
                purge_temperature = None
                if purging:
                    purge_temperature = prepared_temperature
                    if purge_temperature is None:
                        purge_temperature = self._purge_temperature(
                            source, target, request)
                prepared = False
                if purging or not request.print_context:
                    prepared = self._prepare_filament(
                        gcmd, source, target,
                        prepared_temperature=prepared_temperature,
                        fault_generation=fault_generation, request=request,
                        purge_fan=purge_fan if request.print_context else None,
                    )
                request.prepared_filament = bool(
                    request.prepared_filament or prepared
                )
                request.flush_done = True
                if request.print_context:
                    request.final_prime_pending = not purging or (
                        purge_temperature > self._effective_temp(target) + 5.0)
                    request.last_step = "final_temperature"
                    self._wait_for_final_temperature(
                        gcmd, target, fault_generation, request,
                        purge_fan=purge_fan,
                        purge_temperature=purge_temperature,
                        prime=not purging,
                    )
                    self.prepared_epoch = self._print_epoch()
        elif (
            request.flush
            and request.flush_done
            and request.print_context
            and request.last_step == "final_temperature"
        ):
            self._wait_for_final_temperature(
                gcmd, target, fault_generation, request,
                prime=request.final_prime_pending,
            )
            self.prepared_epoch = self._print_epoch()
        return False

    def _execute_runout(self, gcmd, request, live, fault_generation):
        self._check_abort(fault_generation)
        source = request.source
        target = request.target
        prepared_temperature = None
        if live.loaded_slot is None:
            raise RuntimeError("The loaded filament source is unknown")
        temperature = self._runout_temperature(request)
        self._start_heat(temperature)
        if live.loaded_slot != target:
            if self.box.is_physical_slot(live.loaded_slot):
                request.last_step = "unload"
                self._op_step("unload")
                if self.box.tail_loaded(live):
                    self._eject_tail(
                        gcmd, request, live.loaded_slot, fault_generation,
                        temperature=temperature,
                    )
                else:
                    self.box.physical_unload(
                        allow_extruder_retract=False,
                        fault_generation=fault_generation,
                    )
                live = self.box.read_live_state()
                self._check_abort(fault_generation)
            elif live.loaded_slot == self.box.external_slot:
                raise RuntimeError(
                    "External filament is loaded during runout recovery"
                )
            if live.loaded_slot not in (-1, target):
                raise RuntimeError(
                    "Unexpected loaded %s during runout recovery"
                    % self._slot_label(live.loaded_slot)
                )

        if not self._target_ready(target, live):
            request.last_step = "load"
            self._op_step("load")
            self._move_to_wastebin(request)
            self.box.physical_load(
                target, fault_generation=fault_generation,
                replacement_identity=request.replacement_identity,
            )
            prepared_temperature = temperature
            live = self.box.read_live_state()
            self._check_abort(fault_generation)
            if not self._target_ready(target, live):
                raise RuntimeError(
                    "%s load completed without verified final state"
                    % self._slot_label(target)
                )

        self._check_abort(fault_generation)
        self._commit_loaded_slot(target)
        if not request.flush_done:
            request.last_step = "flush"
            prepared = self._prepare_filament(
                gcmd,
                target,
                target,
                temperature_source=source,
                allow_purge=False,
                prime_reason="runout replacement",
                prepared_temperature=prepared_temperature,
                fault_generation=fault_generation,
                request=request,
            )
            request.prepared_filament = bool(
                request.prepared_filament or prepared
            )
            request.flush_done = True
            self.prepared_epoch = self._print_epoch()

    def _runout_temperature(self, request):
        """A same-filament replacement can stay at the saved print target."""
        target = request.pre_box_target
        if target:
            rounded = int(round(target))
            if rounded >= self._min_extrude_temp() + TEMP_TOLERANCE + 1.0:
                return rounded
        return self._purge_temperature(request.source, request.target, request)

    def _min_extrude_temp(self):
        heater = self.printer.lookup_object("extruder").get_heater()
        return getattr(heater, "min_extrude_temp", 170.0)

    def _finish_runout(self, request):
        self._restore_pre_box_target(request)
        self._return_from_service(request)
        if not self._is_print_paused():
            self.repush_after_filament_prepare()

    def _restore_pre_box_target(self, request):
        if not request.pre_box_target or request.pre_box_target <= 0:
            return
        request.settled_temperature = request.pre_box_target
        try:
            self.gcode.run_script_from_command(
                "M104 S%g" % request.pre_box_target
            )
        except Exception:
            self._warn("Could not restore the nozzle temperature from "
                       "before the filament operation.")

    def _unload_physical(self, gcmd, request, live, fault_generation,
                         *, direct_cut=False):
        self._check_abort(fault_generation)
        if live.filament_detected is None:
            raise RuntimeError("Printhead filament sensor state is unavailable")
        source = live.loaded_slot
        if self.box.tail_loaded(live):
            self._eject_tail(gcmd, request, source, fault_generation)
            self._clear_active_spool(source)
            return
        self.purge_retract_pending = False
        self._remember_hotend_filament(source)
        sensor_clear = live.filament_detected is False
        can_cut = not sensor_clear and self._cutter_ready()
        # The unload itself turns it back on once the path is clear.
        with self.box.printhead_sensor_off(after="leave"):
            self._prepare_unload(
                gcmd, request, fault_generation, source, sensor_clear, can_cut,
                direct_cut=direct_cut,
            )
            request.last_step = "unload"
            self._op_step("unload")
            self._check_abort(fault_generation)
            self.box.physical_unload(
                allow_extruder_retract=not sensor_clear
                and request.extruder_released_source != source,
                fault_generation=fault_generation,
                extruder_released=lambda: setattr(
                    request, "extruder_released_source", source),
            )
            self._clear_active_spool(source)

    def _prepare_unload(self, gcmd, request, fault_generation, source,
                        sensor_clear, can_cut, *, direct_cut=False):
        """Prepare the nozzle for unloading; transport follows separately."""
        if sensor_clear:
            return
        if request is None or (
            request.retracted_source != source
            or request.extruder_released_source != source
        ):
            self._start_heat_home_and_wait(
                gcmd,
                self._purge_temperature(source, None, request),
                fault_generation,
                request,
                park_at_chute=True,
                skip_park_if_hot=direct_cut and can_cut,
            )
        cut_completed = False
        if (can_cut and (request is None
                        or request.retracted_source != source)
                and self.box.filament_detected()):
            if request is not None:
                request.last_step = "retract"
            self._op_step("cut")
            if source == self.box.external_slot:
                self._relative_extrude(
                    "box_external_unload", -self.retract_length,
                    self.box.retract_velocity,
                )
            else:
                self.box.retract_for_cut(
                    self.retract_length, fault_generation=fault_generation
                )
            if request is not None:
                request.retracted_source = source
        if request is None or request.cut_source != source:
            if can_cut:
                if request is not None:
                    request.last_step = "cut"
                self._op_step("cut")
                self._check_abort(fault_generation)
                cut_completed = self._cut_filament(request)
            if request is not None:
                request.cut_source = source
        self._check_abort(fault_generation)
        self._move_to_wastebin(request)
        if cut_completed:
            self._shape_unload_tip(fault_generation)

    def _shape_unload_tip(self, fault_generation):
        self.printer.lookup_object("toolhead").wait_moves()
        self._check_abort(fault_generation)
        if not self.box.filament_detected():
            return
        for distance in (UNLOAD_TIP_MM, -UNLOAD_TIP_MM):
            self._check_abort(fault_generation)
            self._relative_extrude(
                "box_unload_tip", distance, self.box.retract_velocity
            )

    def _eject_tail(self, gcmd, request, source, fault_generation,
                    temperature=None):
        """Purge a tail out through the nozzle until the sensor clears."""
        self._check_abort(fault_generation)
        # Keep the outgoing heat with the request even after ejection clears
        # runout state and the source inlet may describe a replacement spool.
        if (request is not None
                and request.consumed_source_temperature is None):
            request.consumed_source_temperature = (
                source, self._purge_temperature(source, None))
        self.box.release_tail(source)
        self._remember_hotend_filament(source)
        with self.box.printhead_sensor_off():
            if request is not None:
                request.last_step = "unload"
            self._start_heat_home_and_wait(
                gcmd,
                (temperature if temperature is not None else
                 self._purge_temperature(source, None, request)),
                fault_generation,
                request,
            )
            self._move_to_wastebin(request)
            self._check_abort(fault_generation)
            self._info(
                gcmd,
                "%s ran out; purging its leftover filament"
                % self._loaded_label(source),
            )
            self._op_step("unload")
            feedrate = self.purge_speed / FILAMENT_AREA * 60.0
            clog_epoch = self.box.clog_event_count
            with (activity(self.printer, 'flushing_leftover_filament',
                           foreground=True), self.box.part_fan_override(0.0),
                  self.box.tail_ejection_feed(
                      source, fault_generation) as check_feed):
                self.gcode.run_script_from_command(
                    "SAVE_GCODE_STATE NAME=box_tail_eject"
                )
                try:
                    self.gcode.run_script_from_command(
                        "M83\nM220 S100\nM221 S100")
                    remaining = self.box.tail_ejection_budget()
                    logging.info("CFS tail ejection allowance: %.1f mm",
                                 remaining)
                    purged = 0.0
                    while self.box.filament_detected():
                        if remaining <= 0.0:
                            self.box.drop_tail(ejection_failed=True)
                            raise RuntimeError(
                                "the printhead sensor still detects filament "
                                "after the allowed tail ejection distance; "
                                "unload again to pull it out by hand"
                            )
                        check_feed()
                        amount = min(PURGE_CHUNK_MM, remaining)
                        purged = self._purge_moves(
                            amount,
                            feedrate,
                            clog_epoch,
                            fault_generation,
                            done=purged,
                            final_batch=False,
                        )
                        remaining -= amount
                    # The end still has to pass the extruder gears.
                    check_feed()
                    self._purge_moves(
                        TAIL_POST_SENSOR_MM,
                        feedrate,
                        clog_epoch,
                        fault_generation,
                        done=purged,
                    )
                finally:
                    self.gcode.run_script_from_command(
                        "RESTORE_GCODE_STATE NAME=box_tail_eject MOVE=0"
                    )

    def _idle_external_service(self):
        return (
            not self._is_print_active()
            and not self._is_print_file_command()
            and not self._is_print_paused()
            and self.resume_recovery is None
        )

    def _free_filament(self, gcmd, request, fault_generation, source):
        """Free normal External filament or a stranded CFS tail."""
        self._remember_hotend_filament(source)
        if source == self.box.external_slot:
            if not self.box.filament_detected():
                return False
            self._prepare_unload(
                gcmd, request, fault_generation, source, False,
                self._cutter_ready(),
            )
            self._check_abort(fault_generation)
            self._relative_extrude(
                "box_external_pull", -EXTERNAL_PULL_MM,
                self.box.retract_velocity,
            )
            return True
        # A stranded CFS tail follows the established manual recovery path.
        can_cut = self._cutter_ready()
        # A retry may start from a nozzle the pause cooled; the pull below
        # is an extruder move too.
        self._start_heat_home_and_wait(
            gcmd,
            self._purge_temperature(source, None, request),
            fault_generation,
            request,
        )
        self._op_step("cut")
        if request is None or request.retracted_source != source:
            self._relative_extrude(
                "box_external_unload",
                -self.retract_length,
                self.box.retract_velocity,
            )
            if request:
                request.retracted_source = source
        if request is None or request.cut_source != source:
            if can_cut:
                self._check_abort(fault_generation)
                self._cut_filament(request, force=True)
            if request:
                request.cut_source = source
        self._check_abort(fault_generation)
        self._move_to_wastebin(request)
        self._check_abort(fault_generation)
        self._relative_extrude(
            "box_external_pull", -EXTERNAL_PULL_MM, self.box.retract_velocity
        )

    def printhead_cleared(self):
        """The printhead sensor went clear: released filament was pulled."""
        self.external_released = False
        self.external_confirmed = False
        self.external_seen_empty = True

    def _release_external(self, gcmd, request, fault_generation):
        """Free the External filament for the user to pull out, once."""
        source = self.box.external_slot
        if self.external_released:
            return
        self._check_abort(fault_generation)
        with self.box.printhead_sensor_off(after="restore"):
            self._free_filament(gcmd, request, fault_generation, source)
        self.external_released = True
        self.external_confirmed = False
        self.box.clear_hotend_feed_pending(source)
        self._clear_active_spool(source)

    def _unload_external(self, gcmd, fault_generation, source=None):
        """Release filament and wait for the user to pull it out: the
        External spool's, or a tail's."""
        self._check_abort(fault_generation)
        tail = source is not None
        if tail:
            self.box.release_tail(source)
        else:
            source = self.box.external_slot
        with self.box.printhead_sensor_off():
            prepared = self._free_filament(
                gcmd, None, fault_generation, source)
            self._check_abort(fault_generation)
            self._op_step("pull")
            self.gcode.run_script_from_command(
                "SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0"
            )
            try:
                self._wait_for_sensor(
                    gcmd,
                    False,
                    timeout=None,
                    fault_generation=fault_generation,
                    action="Pull the leftover filament out" if tail else None,
                )
            finally:
                self.gcode.run_script_from_command(
                    "SET_STEPPER_ENABLE STEPPER=extruder ENABLE=1"
                )
            if tail:
                self.box.finish_tail(source)
            else:
                self.external_released = False
                self.external_confirmed = False
                self.box.clear_hotend_feed_pending(source)
                self._clear_active_spool(source)
            return bool(prepared) and not tail

    def _load_external(self, gcmd, source, fault_generation, request,
                       resume_attendance=False):
        temperature = self._purge_temperature(
            source, self.box.external_slot, request)
        # The user has confirmed insertion. Return to the chute while the
        # nozzle heats, then verify the sensor again before automatic feed.
        early_park = bool(resume_attendance) or (
            request.manual_load and not request.print_context
            and not request.runout_recovery and self._idle_external_service())
        self._start_heat_home_and_wait(
            gcmd, temperature, fault_generation, request,
            park_at_chute=early_park,
        )
        self._check_abort(fault_generation)
        if not early_park:
            self._move_to_wastebin(request)
        self.box.enable_filament_sensor()
        self._op_step("insert")
        if request.print_context:
            # The user confirmed the earlier prompt, but the sensor can
            # change during reheating and service travel. Never feed until
            # revalidated; a new wait must ask for attendance again.
            self._check_abort(fault_generation)
            if not self.box.filament_detected():
                request.last_step = "attendance"
                raise UserStep(
                    "The External spool has no filament",
                    INSERT_EXTERNAL_ACTION,
                    prompt_kind="insert",
                )
        else:
            while True:
                self._op_step("insert")
                temperature_changed = self._wait_for_sensor(
                    gcmd, True, timeout=EXTERNAL_WAIT,
                    fault_generation=fault_generation,
                )
                self._check_abort(fault_generation)
                # The operator may change the nozzle target during attendance.
                if temperature_changed is True:
                    self._start_heat(temperature)
                    self._wait_for_heat(gcmd, temperature, fault_generation)
                self._check_abort(fault_generation)
                # Standalone attendance advances on sensor arrival. If it was
                # removed during reheating, offer the same insert wait again.
                if self.box.filament_detected():
                    break
        self._op_step("load", total_mm=EXTERNAL_FEED_MM)
        self._op_moving(
            0.0, EXTERNAL_FEED_MM, self.box.external_feed_velocity / 60.0
        )
        self._relative_extrude(
            "box_external_feed",
            EXTERNAL_FEED_MM,
            self.box.external_feed_velocity,
        )
        self.op_progress(EXTERNAL_FEED_MM)
        self.box.mark_hotend_feed_pending(self.box.external_slot)
        return temperature

    # ------------------------------------------------------------------
    # Flush and temperature policy
    # ------------------------------------------------------------------

    def _flush_temperature(self, source, target, request=None):
        if not self._will_purge(request, source, target):
            return self._effective_temp(target)
        return self._purge_temperature(source, target, request)

    def _will_purge(self, request, source, target):
        return self._chute_purge_plan(source, target, True, request)[0] > 0.0

    def _chute_purge_plan(self, source, target, allow_purge, request=None):
        if not allow_purge:
            return 0.0, None
        if request is not None and request.chute_flush_volume is not None:
            volume = request.chute_flush_volume * self.flush_multiplier
            return volume / FILAMENT_AREA, "slicer chute volume"
        if (request is not None and request.purge_in_prime_tower
                and request.source_tool is not None
                and request.source_tool != request.target_tool):
            return 0.0, None
        purge, reason = self._purge_plan(source, target, True)
        return purge * self.flush_multiplier, reason

    def _purge_temperature(self, source, target, request=None):
        consumed = (request.consumed_source_temperature
                    if request is not None else None)
        source_temp = (
            self._effective_temp(source, source=True)
            if self.box.is_valid_slot(source)
            else None
        )
        if consumed is not None and consumed[0] == source:
            source_temp = consumed[1]
        hotend = self.box.hotend_filament()
        if hotend and hotend["temperature"] is not None:
            source_temp = max(source_temp or 0, hotend["temperature"])
        target_temp = (
            self._effective_temp(target)
            if self.box.is_valid_slot(target)
            else None
        )
        if target_temp is None:
            return self.default_temp if source_temp is None else source_temp
        if source_temp is None or source_temp <= target_temp + 5.0:
            return target_temp
        return source_temp

    def _start_heat_home_and_wait(
        self, gcmd, temperature, fault_generation, request=None,
        park_at_chute=False, skip_park_if_hot=False,
    ):
        self._start_heat(temperature)
        self._enter_service(request)
        self.gcode.run_script_from_command("HOME_IF_NEEDED AXIS=XY")
        self._check_abort(fault_generation)
        if park_at_chute and (
            not skip_park_if_hot
            or self._nozzle_below(temperature, if_unknown=True)
        ):
            self._move_to_wastebin(request)
            self.printer.lookup_object("toolhead").wait_moves()
        self._wait_for_heat(gcmd, temperature, fault_generation)

    def _start_heat(self, temperature):
        self.gcode.run_script_from_command("M104 S%d" % temperature)

    def _wait_for_heat(self, gcmd, temperature, fault_generation):
        minimum = temperature - TEMP_TOLERANCE
        heater = self.printer.lookup_object("heaters").lookup_heater(
            "extruder"
        )
        current, _target = heater.get_temp(
            self.printer.get_reactor().monotonic()
        )
        operation = self.running_operation()
        if current < minimum or (
            operation is not None and operation.planned("heat")
        ):
            # A planned heat step shows as done even when no wait is left.
            self._op_step("heat", temperature=temperature)
        self._wait_for_temperature(minimum, None, fault_generation,
                                   display_target=temperature)

    def _prepare_hotend(
        self,
        source,
        target,
        fault_generation,
        request,
        temperature_source=None,
    ):
        temperature = self._flush_temperature(
            source if temperature_source is None else temperature_source,
            target, request,
        )
        self._start_heat(temperature)
        self._check_abort(fault_generation)
        self._move_to_wastebin(request)
        self._check_abort(fault_generation)
        return temperature

    def _reheat_after_load(self, source, target, prepared, request=None):
        """A tag read during the load can make the target need more heat."""
        if prepared is None:
            return None
        temperature = self._flush_temperature(source, target, request)
        if temperature <= prepared:
            return prepared
        self._start_heat(temperature)
        return temperature

    def _prepare_filament(
        self,
        gcmd,
        source,
        target,
        temperature_source=None,
        allow_purge=True,
        prime_reason=None,
        prepared_temperature=None,
        fault_generation=None,
        request=None,
        force_prime=False,
        purge_fan=None,
    ):
        """purge_fan, an ExitStack, takes over the fan guard so the last
        snap's fan keeps running until the stack closes."""
        if fault_generation is None:
            fault_generation = self.box.fault_generation
        self._check_abort(fault_generation)
        feed = (
            self.hotend_feed_length
            if self.box.hotend_feed_pending(target)
            else 0.0
        )
        # A slicer can assign only part of the flush to the chute. An
        # explicit zero still permits the short prime for a newly fed path.
        purge, purge_reason = self._chute_purge_plan(
            source, target, allow_purge, request
        )
        prime = 0.0
        print_start = self._print_needs_prime()
        if purge <= 0.0 and (feed > 0.0 or force_prime or print_start):
            prime = self.print_prime_length
            if prime_reason is None and print_start:
                prime_reason = "print start"

        if feed <= 0.0 and purge <= 0.0 and prime <= 0.0:
            return False
        temperature = prepared_temperature
        if temperature is None:
            temperature = (self._purge_temperature(
                source if temperature_source is None else temperature_source,
                target, request,
            ) if purge > 0.0 else self._effective_temp(target))
            self._move_to_wastebin(request)
            self._check_abort(fault_generation)
            self._start_heat(temperature)
        self._wait_for_heat(gcmd, temperature, fault_generation)
        self._op_step("purge", total_mm=feed + max(purge, prime))

        self.last_purge_length = purge
        self.purge_retract_pending = False
        feed_f = self.hotend_feed_speed / FILAMENT_AREA * 60.0
        purge_flow = self.purge_speed
        if self._parsed_is_current() and self.filament_max_volumetric_speed:
            tool = self._metadata_tool(target)
            limits = self.filament_max_volumetric_speed
            if (tool is not None and 0 <= tool < len(limits)
                    and limits[tool] > 0):
                purge_flow = min(purge_flow, limits[tool])
        purge_f = purge_flow / FILAMENT_AREA * 60.0
        prime_f = self.print_prime_speed / FILAMENT_AREA * 60.0
        guard = self.box.part_fan_override(0.0)
        fan_after = 0.0
        if purge_fan is not None:
            purge_fan.enter_context(guard)
            guard = nullcontext()
            fan_after = self.box.snap_fan_speed
        with guard:
            self.gcode.run_script_from_command(
                "SAVE_GCODE_STATE NAME=box_filament_prepare"
            )
            try:
                self.gcode.run_script_from_command("M83\nM220 S100\nM221 S100")
                clog_epoch = self.box.clog_event_count
                if feed > 0.0:
                    self._feed_nozzle(gcmd, feed, feed_f, fault_generation,
                                      clog_epoch)
                if purge > 0.0:
                    logging.info("CFS purge: %.1f mm (%s)", purge, purge_reason)
                    self._info(gcmd, "Flushing %.1f mm of filament" % purge)
                elif prime > 0.0:
                    logging.info("CFS prime: %.1f mm (%s)", prime, prime_reason)
                    self._info(gcmd, "Priming nozzle")
                if purge > 0.0 or prime > 0.0:
                    self._show_purge(
                        purge if purge > 0.0 else prime,
                        purge_f if purge > 0.0 else prime_f,
                        clog_epoch,
                        fault_generation,
                        done=feed,
                        fan_after=fan_after,
                        scrub_intermediate=not (
                            request and request.print_context
                        ),
                        prime=purge <= 0.0,
                    )
            finally:
                self.gcode.run_script_from_command(
                    "RESTORE_GCODE_STATE NAME=box_filament_prepare MOVE=0"
                )
        self.purge_retract_pending = purge > 0.0 or prime > 0.0
        self.box.set_hotend_filament(
            target, self._effective_temp(target), prepared=True)
        self.pause_service_needs_clean = False
        if target == self.box.external_slot:
            self.external_confirmed = True
            self.external_start_pending = False
        return True

    def _purge_plan(self, source, target, allow_purge):
        if not allow_purge:
            return 0.0, None
        if source == target == self.box.external_slot:
            old_tool = self._metadata_tool(source, source=True)
            new_tool = self._metadata_tool(target)
            if (old_tool is not None and new_tool is not None
                    and old_tool != new_tool):
                volume = self._matrix_volume(source, target)
                if volume is not None:
                    return (volume / FILAMENT_AREA,
                            "slicer matrix T%d -> T%d" % (old_tool, new_tool))
        if source != target and self.box.is_valid_slot(source):
            volume = self._matrix_volume(source, target)
            if volume is not None:
                # The matrix is indexed by the file's tools, not slots.
                return max(0.0, volume / FILAMENT_AREA), (
                    "slicer matrix T%d -> T%d" % (
                        self._metadata_tool(source, source=True),
                        self._metadata_tool(target),
                    )
                )
        pending = self.box.hotend_feed_pending(target)
        if source == target and not pending:
            if not self._print_needs_prime():
                return 0.0, None
            if self.box.is_physical_slot(target):
                return self.purge_loaded, "loaded CFS print start"
            if self.external_confirmed:
                return self.purge_loaded, "confirmed external print start"
        previous = self.box.hotend_filament()
        material, color = self.box.filament_identity(target)
        if (previous is None or not material or not color
                or not previous["material"] or not previous["color"]):
            return self.purge_unknown, "unknown hotend filament"
        if previous["material"].upper() != material.upper():
            return self.purge_unknown, "material change"
        if previous["color"].upper() != color.upper():
            return self.purge_color, "color change"
        return self.purge_same, "same filament reload"

    def _feed_nozzle(self, gcmd, distance, feedrate, generation, clog_epoch):
        self._info(gcmd, f'Feeding {distance:.1f} mm of filament into nozzle')
        with activity(self.printer, 'feeding_filament', foreground=True):
            self._check_abort(generation, clog_epoch)
            self._op_moving(0.0, distance, feedrate / 60.0)
            service_extrude(
                self.printer, self.gcode, distance, feedrate,
                lambda: self._check_abort(generation, clog_epoch))
            self.printer.lookup_object('toolhead').wait_moves()
            self.op_progress(distance)
            self._check_abort(generation, clog_epoch)

    def _show_purge(self, distance, *args, prime=False, **kwargs):
        phase = 'priming_filament' if prime else 'purging_filament'
        message = None if prime else f'Flushing {distance:.1f} mm of filament'
        with activity(self.printer, phase, message, foreground=True):
            return self._purge_moves(distance, *args, **kwargs)

    def purge_at_wastebin(self, length):
        generation = self.box.fault_generation
        self.purge_retract_pending = False
        with self.box.part_fan_override(0.0):
            self.gcode.run_script_from_command(
                "SAVE_GCODE_STATE NAME=cfs_manual_purge"
            )
            try:
                self.gcode.run_script_from_command("M83\nM220 S100\nM221 S100")
                self._show_purge(
                    length, self.purge_speed / FILAMENT_AREA * 60.0,
                    self.box.clog_event_count, generation,
                )
            finally:
                self.gcode.run_script_from_command(
                    "RESTORE_GCODE_STATE NAME=cfs_manual_purge MOVE=0"
                )

    def _purge_moves(
        self,
        distance,
        feedrate,
        clog_epoch,
        fault_generation,
        done=0.0,
        fan_after=0.0,
        scrub_intermediate=True,
        final_batch=True,
    ):
        """Purge in chunks, releasing each blob and wiping the final chunk.

        Return completion and distance.

        The fan stops between chunks; the last snap leaves it at fan_after."""
        chunks = int(math.ceil(distance / PURGE_CHUNK_MM))
        for index in range(chunks):
            self._check_abort(fault_generation, clog_epoch)
            amount = distance / chunks
            if index < chunks - 1:
                amount += SNAP_RETRACT_MM
            self._op_moving(done, done + distance / chunks, feedrate / 60.0)
            service_extrude(
                self.printer, self.gcode, amount, feedrate,
                lambda: self._check_abort(fault_generation, clog_epoch))
            self._check_abort(fault_generation, clog_epoch)
            self.box.flush_clean_snap(
                fan_after=fan_after if index == chunks - 1 else 0.0,
                final_chunk=final_batch and index == chunks - 1,
                scrub_intermediate=scrub_intermediate,
            )
            done += distance / chunks
            self.op_progress(done)
            self._check_abort(fault_generation, clog_epoch)
        self._check_abort(fault_generation, clog_epoch)
        return done

    def _wait_for_temperature(self, minimum, maximum, fault_generation,
                              display_target):
        heater = self.printer.lookup_object("heaters").lookup_heater(
            "extruder"
        )
        current, _ = heater.get_temp(self.printer.get_reactor().monotonic())
        phase = 'heating_nozzle'
        if maximum is not None and current > maximum:
            phase = 'cooling_nozzle'
        message = temperature_message(phase, display_target)
        with activity(self.printer, phase, message, foreground=True):
            self._wait_for_temperature_range(
                heater, minimum, maximum, fault_generation)

    def _wait_for_temperature_range(self, heater, minimum, maximum,
                                    fault_generation):
        reactor = self.printer.get_reactor()
        deadline = reactor.monotonic() + self.nozzle_wait_timeout
        while True:
            self._check_abort(fault_generation)
            now = reactor.monotonic()
            current, target = heater.get_temp(now)
            if not math.isfinite(current) or not math.isfinite(target):
                raise RuntimeError("Extruder temperature could not be verified")
            if target <= 0. and minimum > 0.:
                raise RuntimeError("Extruder heating cancelled")
            if current >= minimum and (maximum is None or current <= maximum):
                break
            if target < minimum or (maximum is not None and target > maximum):
                raise RuntimeError(
                    "Extruder target changed during filament service")
            if now >= deadline:
                raise RuntimeError(
                    "Extruder did not reach the service temperature in time")
            reactor.pause(min(deadline, now + TEMP_POLL))
        self._check_abort(fault_generation)

    def _wait_for_final_temperature(
        self, gcmd, target, fault_generation, request, purge_fan=None,
        purge_temperature=None, prime=False,
    ):
        final = self._effective_temp(target)
        request.settled_temperature = final
        self._op_step("temperature", temperature=final)
        if purge_temperature is not None and purge_temperature <= final + 5.0:
            if purge_fan is not None:
                purge_fan.close()
            self._start_heat(final)
            self._wait_for_temperature(
                final - LOOSE_TEMP_FLOOR,
                None, fault_generation, display_target=final,
            )
            request.final_prime_pending = False
            return
        if prime or purge_temperature is not None:
            self._move_to_wastebin(request)
        self._wait_for_temperature_target(
            final, fault_generation, purge_fan,
            slack_above=(5.0 if prime or purge_temperature is not None
                         else TEMP_TOLERANCE),
        )
        if prime or purge_temperature is not None:
            prepared = self._prepare_filament(
                gcmd, target, target, allow_purge=False,
                prime_reason=("after cooling"
                              if purge_temperature is not None else None),
                prepared_temperature=final, fault_generation=fault_generation,
                request=request, force_prime=True,
            )
            request.prepared_filament = bool(
                request.prepared_filament or prepared)
            request.final_prime_pending = False
        self._check_abort(fault_generation)

    def _wait_for_temperature_target(
        self, final, fault_generation, purge_fan=None,
        slack_above=TEMP_TOLERANCE,
    ):
        """Wait for final, with the fan on to cool. Closing purge_fan puts
        back the print's fan the purge left running."""
        reactor = self.printer.get_reactor()
        started = reactor.monotonic()
        self.gcode.run_script_from_command("M104 S%d" % final)
        heater = self.printer.lookup_object("heaters").lookup_heater(
            "extruder"
        )
        current, _target = heater.get_temp(reactor.monotonic())
        fan = purge_fan if purge_fan is not None else ExitStack()
        with fan:
            if current > final + slack_above:
                fan.enter_context(self.box.part_fan_override(1.0))
            else:
                fan.close()  # no blowing on a nozzle that has to reheat
            self._wait_for_temperature(
                final - TEMP_TOLERANCE,
                final + slack_above,
                fault_generation, display_target=final,
            )
        return reactor.monotonic() - started

    def _clean_after_temperature_wait(
        self, elapsed, fault_generation, request
    ):
        if elapsed > LONG_TEMP_WAIT:
            self._check_abort(fault_generation)
            self._enter_service(request)
            self.box.nozzle_clean()
        self._check_abort(fault_generation)

    # ------------------------------------------------------------------
    # State helpers
    # ------------------------------------------------------------------

    def _target_ready(self, target, live):
        if target == self.box.external_slot:
            return live.loaded_slot == target and bool(live.filament_detected)
        return (
            live.loaded_slot == target
            and bool(live.filament_detected)
            and bool(live.tracking)
        )

    def _commit_loaded_slot(self, slot):
        self.external_released = False
        if slot == self.box.external_slot:
            self.box.note_external_source()
        self.box.last_loaded_slot = slot
        self.box.activate_spool(slot)

    def _remember_hotend_filament(self, slot):
        if (
            self.box.is_valid_slot(slot)
            and self.box.hotend_filament() is None
            and not self.box.hotend_feed_pending(slot)
        ):
            self.box.set_hotend_filament(slot, self._effective_temp(slot))

    def _effective_temp(self, slot, source=False):
        value = self._profile_effective_temp(slot, source)
        floor = getattr(self, "service_temperature_floor", None)
        return value if floor is None else max(value, math.ceil(floor))

    def _profile_effective_temp(self, slot, source=False):
        if not self.box.is_valid_slot(slot):
            return self.default_temp
        if self._parsed_is_current():
            values = (
                self.temp_initial_layer
                if self._is_first_layer()
                else self.temp_print
            )
            tool = self._metadata_tool(slot, source=source)
            if values and tool is not None and 0 <= tool < len(values):
                return int(values[tool])
        # Once a runout inlet has been refilled, its profile is for the
        # incoming spool, not the old filament still in the nozzle.
        if (source and self.box._consumed_runout_source(slot) is not None
                and self.box._runout_refill is not None):
            hotend = self.box.hotend_filament()
            if (hotend is not None and hotend["slot"] == slot
                    and hotend["temperature"] is not None):
                return hotend["temperature"]
        profile_temp = self.box.slot_target_temp(slot)
        return int(
            profile_temp if profile_temp is not None else self.default_temp
        )

    def _same_slot_material_changed(self, source, target):
        if source != target or not self.box.hotend_feed_pending(target):
            return False
        hotend = self.box.hotend_filament()
        if hotend is None:
            return True
        previous = hotend["material"], hotend["color"]
        current = self.box.filament_identity(target)
        if not all(previous) or not all(current):
            return True
        return previous != current

    def _metadata_tool(self, slot, source=False):
        if self.mapping_filename is None:
            return slot
        request = self.pending
        if request is not None:
            if source and slot == request.source:
                return request.source_tool
            if not source and slot == request.target:
                return request.target_tool
        return self.active_tool if slot == self.active_slot else None

    def _matrix_volume(self, source, target):
        if (
            not self._parsed_is_current()
            or self.matrix is None
            or not self.box.is_valid_slot(source)
        ):
            return None
        source = self._metadata_tool(source, source=True)
        target = self._metadata_tool(target)
        if (
            source is None
            or target is None
            or source < 0
            or target < 0
            or source >= len(self.matrix)
        ):
            return None
        row = self.matrix[source]
        if target >= len(row):
            return None
        return 0.0 if source == target else row[target]

    def _print_needs_prime(self):
        epoch = self._print_epoch()
        return epoch is not None and self.prepared_epoch != epoch

    def _parsed_is_current(self):
        epoch = self._print_epoch()
        return epoch is not None and self.parsed_epoch == epoch

    def _clear_parsed_data(self):
        self.matrix = None
        self.purge_in_prime_tower = False
        self.temp_print = None
        self.temp_initial_layer = None
        self.filament_max_volumetric_speed = None
        self.parsed_epoch = None

    def _print_epoch(self):
        return self.printer.lookup_object("print_stats").print_start_time

    def _is_first_layer(self):
        layer = self.printer.lookup_object("print_stats").info_current_layer
        return layer is not None and layer <= 1

    def _print_target(self, print_context):
        if not print_context:
            return None
        captured = self.pause_resume_temperature()
        return captured if captured is not None else self._extruder_target()

    def _is_print_file_command(self):
        return self.printer.lookup_object("virtual_sdcard").is_cmd_from_sd()

    def _is_print_active(self):
        stats = self.printer.lookup_object("print_stats", None)
        if stats is not None and stats.state in ("printing", "paused"):
            return True
        sd = self.printer.lookup_object("virtual_sdcard", None)
        return sd is not None and sd.is_active()

    def _is_print_paused(self):
        if self.pause_resume.is_paused:
            return True
        return self.printer.lookup_object("print_stats").state == "paused"

    def _cut_filament(self, request, force=False):
        self._enter_service(request)
        return self.box.cut_filament(force=force)

    def _cutter_ready(self):
        if self.box.cut_x is not None:
            return True
        self._warn(
            "Skipping cutting because cutter is not calibrated; "
            "run CALIBRATE_CUT_POS"
        )
        return False

    def _move_to_wastebin(self, request):
        self._enter_service(request)
        self.box.move_to_wastebin()

    def _enter_service(self, request):
        if request is None or not request.print_context:
            sequence = self.printer.lookup_object("k2_homing_sequence", None)
            if sequence is not None and sequence.ensure_service_clearance():
                return
        self._capture_service_origin(request)
        if request is None:
            return
        if request.service_z is None:
            eventtime = self.printer.get_reactor().monotonic()
            status = self.printer.lookup_object("toolhead").get_status(
                eventtime
            )
            if "z" not in status.get("homed_axes", ""):
                return
            position = self.printer.lookup_object("gcode_move").get_status(
                eventtime
            )["gcode_position"]
            gcode_z_max = (
                position.z + status["axis_maximum"].z - status["position"].z
            )
            origin_z = (
                request.return_position[2]
                if request.return_position is not None
                else position.z
            )
            if request.print_context and origin_z >= gcode_z_max - 0.0001:
                raise self.printer.command_error(
                    "Insufficient Z clearance for filament service"
                )
            request.service_z = max(
                origin_z, min(origin_z + self.toolchange_z_hop, gcode_z_max)
            )
        self._raise_to_service_z(request)

    def _capture_service_origin(self, request):
        if request is None or not request.print_context:
            return
        if request.return_position is not None:
            return
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.wait_moves()
        eventtime = self.printer.get_reactor().monotonic()
        status = toolhead.get_status(eventtime)
        if "z" not in status.get("homed_axes", ""):
            return
        position = self.printer.lookup_object("gcode_move").get_status(
            eventtime
        )["gcode_position"]
        self.gcode.run_script_from_command(
            "SAVE_GCODE_STATE NAME=%s" % SERVICE_STATE
        )
        request.return_position = (position.x, position.y, position.z)
        request.rebase_pause = not self._is_print_paused()

    def _raise_to_service_z(self, request):
        if request.service_z is None:
            return
        eventtime = self.printer.get_reactor().monotonic()
        current = (
            self.printer.lookup_object("gcode_move")
            .get_status(eventtime)["gcode_position"]
            .z
        )
        if current >= request.service_z - 0.0001:
            return
        restore = request.return_position is None
        if restore:
            self.gcode.run_script_from_command(
                "SAVE_GCODE_STATE NAME=%s" % SERVICE_STATE
            )
        try:
            self.gcode.run_script_from_command("G90")
            self.gcode.run_script_from_command(
                "G0 Z%.3f F%.0f" % (request.service_z, self.box.z_velocity)
            )
            self.printer.lookup_object("toolhead").wait_moves()
        finally:
            if restore:
                self.gcode.run_script_from_command(
                    "RESTORE_GCODE_STATE NAME=%s MOVE=0" % SERVICE_STATE
                )

    def _return_from_service(self, request):
        if request.return_position is None or request.service_z is None:
            return
        request.last_step = "return"
        if not self._is_print_paused():
            self._op_step("return")
        if self._is_print_paused():
            # RESUME_BASE makes the only trip back to the print.
            if request.rebase_pause:
                self._rebase_pause_state()
        else:
            self._raise_to_service_z(request)
            x, y, z = request.return_position
            toolhead = self.printer.lookup_object("toolhead")
            self.gcode.run_script_from_command("G90")
            self.gcode.run_script_from_command(
                "G0 X%.3f Y%.3f F%.0f" % (x, y, self.box.travel_velocity)
            )
            toolhead.wait_moves()
            self.gcode.run_script_from_command(
                "G0 Z%.3f F%.0f" % (z, self.box.z_velocity)
            )
            toolhead.wait_moves()
        self.gcode.run_script_from_command(
            "RESTORE_GCODE_STATE NAME=%s MOVE=0" % SERVICE_STATE
        )

    def _rebase_pause_state(self):
        # The pause landed mid-change, so PAUSE_STATE holds a service
        # position. Resume from the print state saved before the change.
        states = self.printer.lookup_object("gcode_move").saved_states
        if SERVICE_STATE not in states:
            raise RuntimeError("Saved print position is unavailable")
        states["PAUSE_STATE"] = copy.deepcopy(states[SERVICE_STATE])

    # ------------------------------------------------------------------
    # Small host actions
    # ------------------------------------------------------------------

    def _stop_for_user(self, gcmd, request, step, raise_error=False):
        request.last_error = step.reason
        if request.print_context and self.pause_resume.cancel_request_pending:
            return False
        if request.runout_recovery:
            self._restore_pre_box_target(request)
        if request.print_context:
            self.block_resume(step.reason, action=step.action,
                              expected_attendance=step.expected_attendance)
            self._op_stop("waiting")
            after_pause = (
                (lambda: self._show_filament_prompt(request, step.prompt_kind))
                if step.prompt_kind else None
            )
            paused = self._is_print_paused()
            if paused:
                # PAUSE cools the nozzle for a wait; this pause is older.
                self.gcode.run_script_from_command(
                    "M104 S%g" % self.box.pause_standby_temperature
                )
            if paused or not self.box.pause_print(
                release_extruder=step.release_extruder, after_pause=after_pause
            ):
                if self.pause_resume.cancel_request_pending:
                    return False
                if step.release_extruder:
                    self._release_extruder()
                if after_pause is not None:
                    after_pause()
            if raise_error:
                raise gcmd.error(self.recovery_instruction())
            if not step.prompt_kind:
                self._warn(self.recovery_notice())
            return False
        # Nothing to resume outside a print: the change ends here, and
        # selecting the slot again carries on.
        self._op_end()
        self.pending = None
        if request.retracted_source is not None:
            self.gcode.run_script_from_command("M104 S0")
        if step.release_extruder:
            self._release_extruder()
        self._info(gcmd, step.idle_message)
        return False

    def _show_filament_prompt(self, request, kind):
        if (request is not self.pending or not self._is_print_paused()
                or self.pause_resume.cancel_request_pending):
            return
        self._open_prompt(kind, request.target_tool)

    def wait_for_filament(self, sd):
        # No PAUSE before homing. Keep the file selected and recheck on M24.
        if self.filament_prompt_open:
            if not self.filament_prompt_open.get("start"):
                return False
            if not self.box.filament_detected():
                return True
            self.clear_resume_recovery()
            return False
        if sd.file_position:
            return False
        external = self.box.external_slot
        metadata = read_metadata(sd.file_path())
        tool = metadata["first_tool"]
        if tool is None and len(metadata["tools"]) == 1:
            tool = metadata["tools"][0]["tool"]
        if not metadata["has_start"] and tool is None:
            return False
        if metadata["source"] == "CFS" or metadata["stock_cfs_commands"]:
            return False
        if metadata["source"] != "EXTERNAL":
            if self.tool_map:
                if self.tool_map.get(tool) != external and set(
                        self.tool_map.values()) != {external}:
                    return False
            elif self.box.drivers:
                return False
        if self.box.filament_detected():
            return False
        sd.require_no_cancel()
        self._prepare_startup_attendance(sd)
        sd.require_no_cancel()
        self.print_tools = {t["tool"]: t for t in metadata["tools"]}
        self.external_start_pending = True
        self.external_seen_empty = True
        self.external_confirmed = False
        self._open_prompt("insert", tool, start=True)
        return True

    def _prepare_startup_attendance(self, sd):
        # The file has not started. Establish only XY and a verified bed
        # gap; precise Z contact remains part of normal START_PRINT.
        watch = self.printer.lookup_object("print_watch")
        sequence = self.printer.lookup_object("k2_homing_sequence")
        toolhead = self.printer.lookup_object("toolhead")
        reactor = self.printer.get_reactor()
        state = toolhead.get_status(reactor.monotonic())
        if not watch.idle_service_clearance(state):
            if not sequence.ensure_service_clearance(require_verified=True):
                raise self.printer.command_error(
                    "Cannot prepare filament service clearance")
            self.gcode.run_script_from_command("HOME_IF_NEEDED AXIS=XY")
        toolhead.wait_moves()
        if not watch.idle_service_clearance(
                toolhead.get_status(reactor.monotonic())):
            raise self.printer.command_error(
                "Cannot verify filament service clearance")
        sd.require_no_cancel()
        center = self.printer.lookup_object("prtouch").home_xy
        position = toolhead.get_position()
        if any(abs(actual - target) > .01 for actual, target in
               zip(position[:2], center)):
            zone = self.printer.lookup_object("extended_zone_transform")
            sequence._move(toolhead, zone, [*center, None],
                           sequence.xy_service_speed)
            sd.require_no_cancel()
            if not watch.idle_service_clearance(
                    toolhead.get_status(reactor.monotonic())):
                raise self.printer.command_error(
                    "Cannot verify filament service clearance")

    def prompt_status(self, detected):
        prompt = self.filament_prompt_open
        if not prompt:
            return {}
        ready = (detected is False if prompt["kind"] == "pull" else
                 detected is True and (prompt["kind"] != "change"
                                       or not self.external_released))
        return dict(prompt, ready=ready)

    def _open_prompt(self, kind, tool, start=False):
        title, detail = FILAMENT_PROMPTS[kind]
        recovery = self.resume_recovery
        if (kind == "insert" and not start and recovery is not None
                and recovery.target == self.box.external_slot
                and recovery.reason.startswith("External spool ran out")):
            detail = "Filament ran out. " + detail
        profile = getattr(self, "print_tools", {}).get(tool, {})
        if start:
            self.startup_service_temperature = self._extruder_target()
            self.startup_service_target_applied = None
        self.filament_prompt_open = dict(
            kind=kind, start=start, title=title, detail=detail,
            material=profile.get("material"), color=profile.get("color"))
        for action in (
            "prompt_begin " + title,
            "prompt_text " + detail,
            "prompt_button Continue print|%s|primary" % (
                "M24" if start else "RESUME"),
            "prompt_button Cancel print|%s|error" % (
                "SDCARD_RESET_FILE" if start else "CANCEL_PRINT"),
            "prompt_show",
        ):
            self.gcode.respond_raw("// action:" + action)

    def _release_extruder(self):
        # Lets the user pull the filament through; the next extruder move
        # enables the motor again.
        self.gcode.run_script_from_command(
            "SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0"
        )

    def _operation_failed(
        self, gcmd, request, exc, fault_generation, raise_error=False
    ):
        request.last_error = str(exc)
        if (request.runout_recovery
                and not self.pause_resume.cancel_request_pending):
            self._restore_pre_box_target(request)
        # Retract, cut, and unload act on the outgoing slot, not the target.
        if (
            request.last_step in ("retract", "cut", "unload")
            and request.source is not None
        ):
            label = self._loaded_label(request.source)
        else:
            label = self._slot_label(request.target, request.target_tool)
        message = box_protocol.format_failed(
            "%s %s" % (label, request.last_step or "change"),
            request.last_error,
        )
        if request.print_context:
            if self.pause_resume.cancel_request_pending:
                self._op_stop("failed")
                if raise_error:
                    raise gcmd.error(message)
                self._warn(message)
                return False
            self.block_resume(message)
            self._op_stop("failed")
            if not self._is_print_paused():
                self.box.pause_print()
            if raise_error:
                raise gcmd.error(self.recovery_instruction())
            self._warn(self.recovery_notice())
            return False
        # Nothing will come back for a hot nozzle outside a print.
        self._op_end()
        self.gcode.run_script_from_command("M104 S0")
        raise gcmd.error("%s. Nozzle heater off." % message.rstrip("."))

    def _run_attendance_request(self, attendance, fault_generation, detected):
        script, completion, expiry, client = attendance["request"]
        attendance["dispatching"] = True
        error = None
        try:
            self._check_abort(fault_generation)
            now = self.printer.get_reactor().monotonic()
            if client.is_closed() or now >= expiry:
                raise self.printer.command_error(
                    "Filament service request expired")
            watch = self.printer.lookup_object("print_watch")
            if watch._paused_service(now) != "motion":
                raise self.printer.command_error(
                    "Filament service is unavailable")
            self.gcode.run_script_from_command(script)
            if script.startswith("M104 S"):
                attendance["temperature_changed"] = True
            self._check_abort(fault_generation)
            if (not detected
                    and script.startswith("PRINT_WATCH_SERVICE_EXTRUDE ")
                    and self.box.filament_detected() is not False):
                # Restore the existing pull-wait state after manual E motion.
                self._release_extruder()
        except Exception as exc:
            error = str(exc)
        finally:
            attendance["dispatching"] = False
            attendance["request"] = None
            completion.complete(error)

    def _wait_for_sensor(
        self, gcmd, detected, timeout, fault_generation, action=None
    ):
        reactor = self.printer.get_reactor()
        deadline = None if timeout is None else reactor.monotonic() + timeout
        if action is None:
            action = (
                "Insert external filament"
                if detected
                else "Pull external filament out"
            )
        self._info(gcmd, action)
        if self.box.filament_detected() == detected:
            self._check_abort(fault_generation)
            return False
        # The command still owns the machine and G-code mutex. Offer only
        # explicit attended service via its own loop; never unlock arbitrary
        # commands or race an automatic transition with a queued service move.
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.wait_moves()
        origin = tuple(toolhead.get_position()[:3])
        attendance = {"open": True, "request": None, "dispatching": False,
                      "detected": detected, "temperature_changed": False}
        self.manual_attendance = attendance
        try:
            while True:
                self._check_abort(fault_generation)
                if attendance["request"] is not None:
                    self._run_attendance_request(
                        attendance, fault_generation, detected)
                    continue
                if self.box.filament_detected() == detected:
                    break
                now = reactor.monotonic()
                if deadline is not None and now >= deadline:
                    raise RuntimeError("External filament insertion timed out")
                wake = now + SENSOR_POLL
                reactor.pause(
                    min(wake, deadline) if deadline is not None else wake
                )
            # Close admission before returning to the captured service pose.
            # It is a machine coordinate, not a stale saved G-code position.
            watch = self.printer.lookup_object("print_watch", None)
            current = tuple(toolhead.get_position()[:3])
            if current != origin:
                if (current[2] != origin[2] or watch is None
                        or watch._paused_service(reactor.monotonic())
                        != "motion"):
                    raise self.printer.command_error(
                        "Cannot restore the filament service position")
            attendance["open"] = False
            self._check_abort(fault_generation)
            if current != origin:
                zone = self.printer.lookup_object("extended_zone_transform")
                speed = min(50., self.box.travel_velocity / 60.)
                zone.manual_move(list(origin[:2]), speed)
                toolhead.wait_moves()
                self._check_abort(fault_generation)
                if any(abs(a - b) > .01 for a, b in zip(
                        toolhead.get_position()[:3], origin)):
                    raise self.printer.command_error(
                        "Filament service position was not restored")
            if self.box.filament_detected() != detected:
                raise self.printer.command_error(
                    "Filament sensor changed during service return; "
                    "retry the operation")
            return attendance["temperature_changed"]
        finally:
            attendance["open"] = False
            if attendance["request"] is not None:
                attendance["request"][1].complete("Filament attendance ended")
                attendance["request"] = None
            self.manual_attendance = None

    def _relative_extrude(self, name, distance, speed):
        self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=%s" % name)
        try:
            self.gcode.run_script_from_command("M83\nM220 S100\nM221 S100")
            generation = self.box.fault_generation
            service_extrude(
                self.printer, self.gcode, distance, speed,
                lambda: self._check_abort(generation))
            self.printer.lookup_object("toolhead").wait_moves()
        finally:
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=%s MOVE=0" % name
            )

    def _runout_slot(self):
        origin = self.box.runout_origin
        return (
            origin
            if self.box.is_valid_slot(origin)
            else self.box.last_loaded_slot
        )

    def _pause_runout(
        self,
        gcmd,
        reason,
        feed_tail=True,
        skip_retract_wipe=False,
        action=LOAD_FILAMENT_ACTION,
    ):
        if self.pause_resume.cancel_request_pending:
            return False
        target = (
            self.pending.target
            if self.pending is not None
            else self._runout_slot()
        )
        automatic = self.box.is_valid_slot(target)
        if not automatic:
            # RESUME has no slot to retry; only a Box load clears this.
            action = LOAD_SLOT_ACTION
        self.block_resume(
            reason,
            target=target if automatic else None,
            automatic=automatic,
            action=action,
        )
        external = automatic and target == self.box.external_slot
        if not external:
            self._warn(self.recovery_notice())
        if not self.box.pause_print(
            synchronous=True, skip_retract_wipe=skip_retract_wipe
        ):
            if self.pause_resume.cancel_request_pending:
                return False
            raise RuntimeError("PAUSE did not settle before runout recovery")
        if self.pause_resume.cancel_request_pending:
            return False
        if feed_tail:
            self._feed_runout_tail(gcmd)
        if external and not self.pause_resume.cancel_request_pending:
            self._open_prompt("insert", self.active_tool)
        return False

    def _check_abort(self, fault_generation, clog_epoch=None):
        try:
            self.box.check_operation_abort(fault_generation)
            if (
                clog_epoch is not None
                and self.box.clog_event_count != clog_epoch
            ):
                raise RuntimeError("clog detected during filament preparation")
        except Exception as exc:
            if isinstance(exc, RuntimeError):
                raise
            raise RuntimeError(str(exc))

    def _runout_retract_wipe(self):
        try:
            can_extrude = (
                self.printer.lookup_object("extruder").get_heater().can_extrude
            )
        except Exception:
            can_extrude = False
        if not can_extrude:
            return False
        try:
            with saved_motion(self.printer, self.gcode, "_box_runout_wipe"):
                self.gcode.run_script_from_command(
                    "_RETRACT_WIPE RETRACT=%.1f" % RUNOUT_RETRACT_MM
                )
        except Exception:
            self._warn("Unable to retract/wipe before automatic runout swap")
            return False
        return True

    def _feed_runout_tail(self, gcmd, distance=EXTERNAL_FEED_MM):
        try:
            can_extrude = (
                self.printer.lookup_object("extruder").get_heater().can_extrude
            )
        except Exception:
            can_extrude = False
        if not can_extrude:
            return
        # A pause with insufficient Z clearance can leave the head over
        # the part. Only push a runout tail when the chute was reached.
        x, y = self.box._zone().service_position()[:2]
        if (abs(x - self.box.wastebin_x) > 0.01
                or abs(y - self.box.wastebin_y) > 0.01):
            self._warn(
                "Runout tail was left in place because the chute was not"
                " reached")
            return
        self._info(
            gcmd, "Feeding %.0fmm to clear the extruder gears" % distance
        )
        self._relative_extrude(
            "box_runout_tail", distance, self.box.external_feed_velocity
        )

    def _extruder_target(self):
        try:
            return (
                self.printer.lookup_object("extruder")
                .get_heater()
                .get_status(self.printer.get_reactor().monotonic())["target"]
            )
        except Exception:
            return None

    def _clear_active_spool(self, slot):
        self.box.clear_active_spool(slot)

    def _info(self, responder, message):
        responder.respond_info(str(message))

    def _warn(self, message):
        for line in str(message).splitlines():
            self.gcode.respond_raw("!! " + line)

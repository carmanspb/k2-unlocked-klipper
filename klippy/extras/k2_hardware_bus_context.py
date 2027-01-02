# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2027 Simon P. <219259732+carmanspb@users.noreply.github.com>
#
# This file may be distributed under the terms of the GNU General Public
# License version 3 or later.
#
# Part of K2 Unlocked Hardware Bus client.
# Source: https://github.com/carmanspb/k2-unlocked-klipper
"""Capture authoritative Klippy facts for the native daemon.

No wire access or scheduling lives here. Unknown facts are conservative;
daemon admission revalidates the published generation and revision.
"""

CTX_IDLE = 1 << 0
CTX_PRINTING = 1 << 1
CTX_HOMING = 1 << 2
CTX_CFS_PATH = 1 << 3
CTX_MOTOR_STARTUP = 1 << 4
CTX_STRAP_HELD = 1 << 5
CTX_STRAP_RESTORED = 1 << 6
CTX_SIDE_ELIGIBLE = 1 << 7
CTX_STARTUP_TERMINAL = 1 << 8
CTX_SHUTDOWN = 1 << 9
CTX_PAUSED = 1 << 10
CTX_RECLAIM_SAFE = 1 << 11
CTX_MOTOR_TERMINAL = 1 << 16
CTX_MOTOR_READY = 1 << 17


def capture_context(client):
    """Capture only actual Klipper-owned facts. Unknown stays unknown."""
    flags = 0
    motor = client.printer.lookup_object("motor_control", None)
    box = client.printer.lookup_object("box", None)
    motor_gen = getattr(motor, "_startup_generation", 0)
    cfs_gen = getattr(box, "_connection_generation", 0)
    if client.printer.is_shutdown():
        return (CTX_SHUTDOWN, motor_gen, cfs_gen)
    state = client.printer.get_state_message()[1]
    if state != "ready":
        # Before ready, allow read-only identity observation, no unsafe
        # context authority. Actual startup starts on an existing event.
        return flags, motor_gen, cfs_gen
    homing = client.printer.lookup_object("homing", None)
    stats = client.printer.lookup_object("print_stats", None)
    check_homing = getattr(homing, "has_active_homing_session", None)
    homes_known = callable(check_homing)
    homing_active = bool(client._home_moves or (
        check_homing() if homes_known else False))
    if homing_active:
        flags |= CTX_HOMING
    print_state = getattr(stats, "state", None)
    if print_state in ("printing", "paused"):
        flags |= CTX_PRINTING
        if print_state == "paused":
            flags |= CTX_PAUSED
        client._print_pending = False
    elif client._print_pending:
        # Pre-start occurs before PrintStats transitions to printing.
        flags |= CTX_PRINTING
    path_active = False
    actual_path_active = True
    release_active = False
    path_known = box is not None
    if box is not None:
        engine = getattr(box, "change_engine", None)
        active_op = getattr(engine, "running_operation", None)
        if not callable(active_op):
            path_known = False
        actual_path_active = bool(
            getattr(box, "operation_depth", 0)
            or getattr(box, "rfid_forced", ())
            or getattr(getattr(box, "api", None), "active", None) is not None
            or (active_op() if callable(active_op) else True))
        path_active = bool(actual_path_active
            or getattr(engine, "pending", None)
            or getattr(engine, "resume_recovery", None))
        release_address = getattr(box, "_transport_release_address", None)
        release_active = release_address is not None
        if type(release_address) is int and 1 <= release_address <= 4:
            flags |= 1 << (11 + release_address)
    if path_active:
        flags |= CTX_CFS_PATH
    if motor is not None:
        if (getattr(motor, "_startup_started", False)
                and not getattr(motor, "_startup_complete", False)):
            flags |= CTX_MOTOR_STARTUP
        # Captured proof can authorize only this exact motor startup epoch.
        if client._strap_epoch == motor_gen:
            if client._strap_proof == "held":
                flags |= CTX_STRAP_HELD
            elif client._strap_proof == "restored":
                flags |= CTX_STRAP_RESTORED
    if motor is not None and motor.startup_completion_token() is not None:
        flags |= CTX_MOTOR_TERMINAL
        if (getattr(motor, "is_ready", False)
                and getattr(motor, "motor_params_init", False)):
            flags |= CTX_MOTOR_READY
        if box is not None and getattr(box, "drivers_ready", False):
            flags |= CTX_STARTUP_TERMINAL
    # Never label background/unknown work idle merely because it is not
    # printing. Read the actual toolhead queue in this same reactor turn.
    if homes_known and path_known and print_state is not None:
        toolhead = client.printer.lookup_object("toolhead", None)
        if toolhead is not None:
            end, now, empty = toolhead.check_busy(client.reactor.monotonic())
            if empty and end <= now:
                if (not release_active and
                        not flags & (CTX_PRINTING | CTX_HOMING | CTX_CFS_PATH)):
                    flags |= CTX_IDLE
                # This narrow fact does not assert the logical path is
                # empty; exact same-UID recovery may be needed while
                # a paused print still owns a retained path.
                if (not actual_path_active and not release_active
                        and not homing_active and
                        flags & (CTX_PAUSED | CTX_IDLE)):
                    flags |= CTX_RECLAIM_SAFE
    side = getattr(box, "external_rfid_context", None)
    if callable(side) and side(client.reactor.monotonic()) is not None:
        flags |= CTX_SIDE_ELIGIBLE
    return flags, motor_gen, cfs_gen

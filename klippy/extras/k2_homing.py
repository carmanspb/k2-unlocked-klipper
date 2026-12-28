# Copyright (C) 2026 36573259+Jacob10383@users.noreply.github.com
# This file may be distributed under the terms of the GNU GPLv3 license.
# Managed homing ported from Jacob10383/kalico at
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350, klippy/extras/homing.py.
# Modified for K2 Unlocked Klipper on 2026-11-27.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
# Probe selection and print/cleaning workflows remain outside this layer.
import logging
from .motor_control import (
    MOTOR_COMMAND_TIMEOUT, MOTOR_NO_ACK_TIMEOUT,
    format_fault_summary as _format_motor_fault_summary)


def _klog(msg, *args, **kwargs):
    kwargs.get("level", logging.info)("k2_homing: " + msg, *args)


class ManagedHomingMixin:
    def _init_k2_homing(self, config):
        self.config = config
        self.active_hmove = None
        self.debris_park = None
        self._standalone_session = False
        self.motor_fault_abort_reason = None
        self._session_active = False
        self._session_axes = ()
        self._session_z_align = False
        self._session_aborted = False
        self._session_abort_result = None
        self._abort_in_progress = False
        self._abort_cleanup_pending = False
        self._abort_had_active_hmove = False
        self._abort_z_align_aborted = False
        self._abort_keep_z_enabled = False
        self._debris_stop = False
        self._session_stall_mode_active = False
        self._reset_startup_motion_primes()
        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect)
        self.printer.register_event_handler(
            "gcode:request_restart", self._handle_request_restart)

    def _reset_startup_motion_primes(self):
        self._xy_startup_prime_pending = True
        self._z_align_rise_prime_pending = True

    def _handle_connect(self):
        self._reset_startup_motion_primes()

    def _handle_request_restart(self, _print_time):
        self._reset_startup_motion_primes()

    def consume_xy_startup_prime(self):
        if not self._xy_startup_prime_pending:
            return False
        self._xy_startup_prime_pending = False
        return True

    def consume_z_align_rise_startup_prime(self):
        if not self._z_align_rise_prime_pending:
            return False
        self._z_align_rise_prime_pending = False
        return True

    def _lookup_motor_control(self):
        return self.printer.lookup_object("motor_control", None)

    @staticmethod
    def _collect_active_faults(result):
        if not isinstance(result, dict):
            return {}
        return {
            axis: detail for axis, detail in result.items()
            if isinstance(detail, dict) and detail.get("active")
        }

    @staticmethod
    def _collect_active_errors(result):
        if not isinstance(result, dict):
            return {}
        return {
            axis: detail for axis, detail in result.items()
            if isinstance(detail, dict) and detail.get("has_error")
        }

    @staticmethod
    def _format_fault_summary(faults):
        if not faults:
            return "none"
        return _format_motor_fault_summary(
            faults, axis_labeler=lambda axis: str(axis).upper(),
            empty_text="none")

    def _set_homing_stall_mode(self, mode):
        motor = self._lookup_motor_control()
        return {} if motor is None else motor.set_homing_stall_mode(mode)

    def _enter_homing_stall_mode(self):
        if self._session_stall_mode_active:
            return
        self._session_stall_mode_active = True
        self._set_homing_stall_mode(1)
        if self._session_aborted:
            # An abort may have restored mode while this multi-axis request
            # yielded. Restore again after its final command has completed.
            self._session_stall_mode_active = True
            self._restore_homing_stall_mode()
            self._check_homing_cancelled()

    def _restore_homing_stall_mode(self):
        if not self._session_stall_mode_active:
            return
        try:
            self._set_homing_stall_mode(2)
        except Exception:
            self.printer.invoke_shutdown(
                "Could not restore normal motor protection after homing")
            raise
        self._session_stall_mode_active = False

    def _query_kinematic_protection(
            self, data=11, timeout=MOTOR_COMMAND_TIMEOUT):
        motor = self._lookup_motor_control()
        if motor is None:
            return {}
        return motor.query_kinematic_protection_status(
            data=data, timeout=timeout)

    def _clear_kinematic_fault_latches(
            self, data=5, timeout=MOTOR_NO_ACK_TIMEOUT):
        motor = self._lookup_motor_control()
        if motor is None:
            return {}
        return motor.clear_kinematic_fault_latches(
            data=data, timeout=timeout)

    def _recover_kinematic_faults_for_homing_start(
            self, query_data=11, clear_data=5,
            timeout=MOTOR_COMMAND_TIMEOUT):
        motor = self._lookup_motor_control()
        return motor.recover_kinematic_faults_for_homing_start(
            query_data=query_data, clear_data=clear_data, timeout=timeout)

    def _check_homing_cancelled(self):
        if self._session_aborted or self.is_homing_abort_in_progress():
            raise self.printer.command_error(
                self.motor_fault_abort_reason or "Homing aborted")

    def _set_active_hmove(self, hmove):
        if self._standalone_session and self.active_hmove is None:
            self._check_standalone_cleanup()
            self.end_homing_session()
        self._check_homing_cancelled()
        hmove._owns_homing_session = not self._session_active
        if hmove._owns_homing_session:
            self.begin_homing_session()
            self._standalone_session = True
        self.active_hmove = hmove

    def _check_standalone_cleanup(self):
        if self.is_homing_abort_in_progress():
            raise self.printer.command_error("Homing abort cleanup pending")

    def _clear_active_hmove(self, hmove):
        if self.active_hmove is hmove:
            self.active_hmove = None
            if self._debris_stop and not hmove.clean_external_stop:
                self._debris_stop = False
            if self._abort_cleanup_pending:
                self._abort_in_progress = True
                try:
                    self._finish_homing_abort()
                finally:
                    self._abort_in_progress = False
            if (getattr(hmove, "_owns_homing_session", False)
                    and not self._session_aborted):
                self.end_homing_session()

    def _normalize_session_axes(self, axes):
        if axes is None:
            return ()
        if isinstance(axes, (list, tuple)):
            raw = "".join(str(axis) for axis in axes)
        else:
            raw = str(axes)
        seen = []
        for axis in raw.upper():
            if axis in ("X", "Y", "Z") and axis not in seen:
                seen.append(axis)
        return tuple(seen)

    def begin_homing_session(self, axes=None, z_align=False):
        axes = self._normalize_session_axes(axes)
        if self._session_active and self._session_aborted:
            if (self.is_homing_abort_in_progress()
                    or self.active_hmove is not None):
                raise self.printer.command_error("Homing abort cleanup pending")
            self.end_homing_session()
        if self._session_active:
            merged = list(self._session_axes)
            for axis in axes:
                if axis not in merged:
                    merged.append(axis)
            self._session_axes = tuple(merged)
            self._session_z_align = self._session_z_align or bool(z_align)
            return False
        self._session_active = True
        self._session_axes = axes
        self._session_z_align = bool(z_align)
        self._session_aborted = False
        self._session_abort_result = None
        self._abort_in_progress = False
        self._abort_cleanup_pending = False
        self._abort_had_active_hmove = False
        self._abort_z_align_aborted = False
        self._abort_keep_z_enabled = False
        self._debris_stop = False
        self._session_stall_mode_active = False
        self.motor_fault_abort_reason = None
        return True

    def end_homing_session(self):
        self._standalone_session = False
        self._session_active = False
        self._session_axes = ()
        self._session_z_align = False
        self._session_aborted = False
        self._session_abort_result = None
        self._abort_in_progress = False
        self._abort_cleanup_pending = False
        self._abort_had_active_hmove = False
        self._abort_z_align_aborted = False
        self._abort_keep_z_enabled = False
        self._debris_stop = False
        self._session_stall_mode_active = False
        self.motor_fault_abort_reason = None

    def has_active_homing_session(self):
        return (
            self._session_active and not self._session_aborted
            and not self._abort_in_progress)

    def is_homing_session_aborted(self):
        return self._session_aborted

    def is_homing_abort_in_progress(self):
        return self._abort_in_progress or self._abort_cleanup_pending

    def get_status(self, eventtime):
        return {
            "active": self.has_active_homing_session(),
            "axes": self._session_axes,
            "aborted": self._session_aborted,
            "cleanup_pending": self.is_homing_abort_in_progress(),
            "reason": self.motor_fault_abort_reason,
        }

    def _invalidate_kinematic_homing_state(self):
        toolhead = self.printer.lookup_object("toolhead")
        kin = toolhead.get_kinematics()
        kin.clear_homing_state("xyz")

    def _mark_motor_control_not_homing(self):
        motor = self._lookup_motor_control()
        if motor is not None:
            motor.is_homing = False

    def _should_abort_z_align(self):
        z_align = self.printer.lookup_object("z_align", None)
        if z_align is not None and z_align.is_active():
            return True
        return bool(self._session_z_align)

    def _build_homing_abort_result(
            self, protection_after_clear=None, persistent_faults=None):
        return {
            "reason": self.motor_fault_abort_reason,
            "axes": tuple(self._session_axes),
            "active_hmove": self._abort_had_active_hmove,
            "z_align_aborted": self._abort_z_align_aborted,
            "cleanup_pending": self._abort_cleanup_pending,
            "protection_after_clear": protection_after_clear or {},
            "persistent_faults": persistent_faults or {},
        }

    def _can_hold_debris_park(self, status=None):
        # Check before clearing latches: a concurrent motor fault must
        # never be mistaken for a camera-only stop.
        motor = self._lookup_motor_control()
        try:
            if status is None:
                status = self._query_kinematic_protection()
            if not status or not set(motor.kinematic_axes).issubset(status):
                return False
            if any(status[axis].get("active") is not False
                   or status[axis].get("has_error") is not False
                   for axis in motor.kinematic_axes):
                return False
            enables = self.printer.lookup_object("stepper_enable")
            return all(enables.lookup_enable(name).is_motor_enabled()
                       for name in ("stepper_x", "stepper_y"))
        except Exception:
            logging.exception("Could not verify motors after debris stop")
            return False

    def discard_debris_park(self):
        if self.debris_park is not None:
            self.debris_park = None
            self._invalidate_kinematic_homing_state()

    def _finish_homing_abort(self):
        self.debris_park = None
        hold_xy = False
        try:
            z_align = self.printer.lookup_object("z_align", None)
            if z_align is not None:
                z_align.invalidate_homing_state()
                hold_xy = self._debris_stop and self._can_hold_debris_park()
            self._mark_motor_control_not_homing()
        finally:
            steppers = self.printer.lookup_object("stepper_enable")
            if not hold_xy:
                self._invalidate_kinematic_homing_state()
                if self._abort_keep_z_enabled:
                    steppers.set_motors_enable(
                        ["stepper_x", "stepper_y"], False)
                else:
                    steppers.motor_off()
        protection_after_clear = {}
        persistent_faults = {}
        try:
            self._clear_kinematic_fault_latches(data=5)
            protection_after_clear = self._query_kinematic_protection(
                data=11, timeout=MOTOR_COMMAND_TIMEOUT)
            persistent_faults = self._collect_active_faults(
                protection_after_clear)
        except Exception:
            _klog(
                "failed clearing/rechecking kinematic faults "
                "after abort", level=logging.exception)
        try:
            self._restore_homing_stall_mode()
        except Exception:
            _klog(
                "failed restoring MOTOR_STALL_MODE DATA=2 "
                "after abort", level=logging.exception)
        if hold_xy:
            if (self._debris_stop and not self._session_stall_mode_active
                    and self._can_hold_debris_park(protection_after_clear)):
                toolhead = self.printer.lookup_object("toolhead")
                self.debris_park = tuple(toolhead.get_position())
            else:
                self._invalidate_kinematic_homing_state()
                steppers.set_motors_enable(["stepper_x", "stepper_y"], False)
        if persistent_faults:
            self.motor_fault_abort_reason = (
                "Persistent motor protection fault after abort cleanup (%s)"
                % (self._format_fault_summary(persistent_faults),))
        result = self._build_homing_abort_result(
            protection_after_clear, persistent_faults)
        result["cleanup_pending"] = False
        self._session_abort_result = dict(result)
        self._abort_cleanup_pending = False
        return result

    def request_homing_abort(self, reason, detail=None, abort_z_align=True,
                             keep_z_enabled=False, cancelled_print=False):
        if self._session_abort_result is not None:
            return dict(self._session_abort_result)
        if self._abort_in_progress:
            return self._build_homing_abort_result()
        if self._session_aborted:
            if self._abort_cleanup_pending and self.active_hmove is None:
                self._abort_in_progress = True
                try:
                    return self._finish_homing_abort()
                finally:
                    self._abort_in_progress = False
            return self._build_homing_abort_result()
        self._abort_in_progress = True
        self._session_aborted = True
        self._abort_keep_z_enabled = bool(keep_z_enabled)
        self._debris_stop = (keep_z_enabled and self.active_hmove is not None
                             and detail == {"source": "bed_inspection"})
        self.motor_fault_abort_reason = reason
        z_align = self.printer.lookup_object("z_align", None)
        try:
            _klog(
                "request_homing_abort reason=%s detail=%s",
                reason, detail, level=logging.warning)
            if abort_z_align and z_align is not None:
                self._abort_z_align_aborted = bool(z_align.abort_internal(
                    reason=reason, motor_off=False,
                    restore_motor_mode=False,
                    cancelled_at_rest=(cancelled_print
                                       and self.active_hmove is None)))
            self._abort_had_active_hmove = self.active_hmove is not None
            self._abort_cleanup_pending = True
            if self.active_hmove is not None:
                self.active_hmove.request_external_force_stop(
                    reason=reason, immediate=True)
                return self._build_homing_abort_result()
            return self._finish_homing_abort()
        finally:
            self._abort_in_progress = False

    def request_motor_fault_abort(self, detail=None):
        self._debris_stop = False
        self.discard_debris_park()
        axes = ()
        source = None
        fault_summary = None
        if isinstance(detail, dict):
            axes = tuple(sorted(detail.get("axes", {}).keys()))
            source = detail.get("source")
            active_faults = self._collect_active_faults(detail.get("axes", {}))
            if active_faults:
                fault_summary = self._format_fault_summary(active_faults)
        if fault_summary:
            reason = "Motor protection fault aborted homing (%s)" % (
                fault_summary,)
        else:
            axis_text = ",".join(axes) if axes else (source or "unknown")
            reason = "Motor protection fault aborted homing (%s)" % (axis_text,)
        return self.request_homing_abort(
            reason=reason, detail=detail,
            abort_z_align=self._should_abort_z_align())

    def _start_managed_homing_session(self, requested_axes, z_align=False):
        blocker = self._lookup_motor_control().get_homing_fault_blocker()
        if blocker:
            raise self.printer.command_error(blocker)
        session_created = self.begin_homing_session(
            axes=requested_axes, z_align=z_align)
        if not session_created:
            return False
        try:
            try:
                recovery = self._recover_kinematic_faults_for_homing_start(
                    query_data=11, clear_data=5,
                    timeout=MOTOR_COMMAND_TIMEOUT)
            except Exception as err:
                raise self.printer.command_error(
                    "Motor protection recovery failed before homing: %s"
                    % (err,))
            self._check_homing_cancelled()
            if recovery.get("active_before") or recovery.get("cleared"):
                self.discard_debris_park()
            persistent = recovery.get("persistent_errors", {})
            if persistent:
                reason = (
                    "Persistent motor protection fault before homing (%s)"
                    % (self._format_fault_summary(persistent),))
                self.request_homing_abort(
                    reason=reason,
                    detail={
                        "source": "homing_session_start",
                        "recovery": recovery,
                    },
                    abort_z_align=False)
                raise self.printer.command_error(
                    self.motor_fault_abort_reason or reason)
            self._enter_homing_stall_mode()
            return True
        except Exception:
            if not self._session_aborted:
                self.request_homing_abort(
                    "Could not prepare motors for homing", abort_z_align=False)
            raise

    def _finish_managed_homing_session(self):
        if not self._session_active:
            return
        self._check_homing_cancelled()
        protection = {}
        persistent = {}
        try:
            protection = self._query_kinematic_protection(
                data=11, timeout=MOTOR_COMMAND_TIMEOUT)
            self._check_homing_cancelled()
            persistent = self._collect_active_errors(protection)
        finally:
            self._restore_homing_stall_mode()
        self._check_homing_cancelled()
        if persistent:
            reason = (
                "Motor protection fault still active at homing end (%s)"
                % (self._format_fault_summary(persistent),))
            self.request_homing_abort(
                reason=reason,
                detail={
                    "source": "homing_session_finish",
                    "protection": protection,
                },
                abort_z_align=False)
            raise self.printer.command_error(
                self.motor_fault_abort_reason or reason)
        self.end_homing_session()

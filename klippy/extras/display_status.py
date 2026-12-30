# Module to handle M73 and M117 display status commands
#
# Copyright (C) 2018-2020  Kevin O'Connor <kevin@koconnor.net>
# Copyright (C) 2018  Eric Callahan <arksine.code@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import math
from contextlib import contextmanager


M73_TIMEOUT = 5.
ACTIVITY_COMMANDS = {
    'END_PRINT': 'finishing_print',
    'PAUSE': 'pausing_print',
    'RESUME': 'resuming_print',
    'CANCEL_PRINT': 'canceling_print',
    'G28': 'homing',
    'BED_MESH_CALIBRATE': 'measuring_bed',
    'Z_TILT_ADJUST': 'leveling_bed',
    'BELT_TENSION': 'adjusting_belts',
    'SHAPER_CALIBRATE': 'measuring_vibrations',
    'TEST_RESONANCES': 'measuring_vibrations',
    'SCREWS_TILT_CALCULATE': 'measuring_bed_screws',
    'PID_CALIBRATE': 'calibrating_heater',
    'NOZZLE_CLEAN': 'cleaning_nozzle',
    'LOAD_FILAMENT': 'loading_filament',
    'UNLOAD_FILAMENT': 'unloading_filament',
    'HOME_Z_PRECISE': 'probing_z',
    'Z_TILT_ADJUST_BASE': 'leveling_bed',
    'PRTOUCH_SCRUB': 'cleaning_nozzle',
    'CALIBRATE_CUT_POS': 'calibrating_cutter',
    'BOX_CUT': 'cutting_filament',
    'BOX_GO_TO_WASTEBIN': 'moving_to_chute',
    'FILAMENT_RETURN_FROM_PAUSE': 'returning_to_print',
    'PARK': 'parking_toolhead',
    '_PARK_FINISHED_PRINT': 'parking_toolhead',
    '_SEPARATE_FINISHED_PRINT': 'clearing_print',
    'CARTOGRAPHER_NOZZLE_CALIBRATE': 'calibrating_cartographer',
    'INPUT_SHAPING': 'measuring_vibrations',
    'BEDPID': 'calibrating_heater',
    'NOZZLE_PID': 'calibrating_heater',
    'PURGE_FILAMENT': 'purging_filament',
    '_RUNOUT_REFILL': 'changing_filament',
}

PRINTER_ACTIVITIES = {
    "adjusting_belts": "Adjusting belt tension",
    "calibrating_heater": "Calibrating heater",
    "canceling_print": "Canceling print",
    "chamber_assist": "Heating chamber with the bed",
    "changing_filament": "Changing filament",
    "cleaning_nozzle": "Cleaning nozzle",
    "cooling_bed": "Cooling bed",
    "cooling_nozzle": "Cooling nozzle",
    "cooling_nozzle_to_probe": "Cooling nozzle before probing",
    "cutting_filament": "Cutting filament",
    "finishing_print": "Finishing print",
    "heating_bed": "Heating bed",
    "heating_chamber": "Heating chamber",
    "heating_nozzle": "Heating nozzle",
    "homing": "Homing",
    "idle_custom": "Idle timeout",
    "idle_paused": "Idle timeout. Nozzle heater off.",
    "idle_shutdown": "Idle timeout. Motors and heaters off.",
    "inserting_filament": "Insert filament",
    "leveling_bed": "Leveling the bed",
    "loading_filament": "Loading filament",
    "measuring_bed": "Measuring bed mesh",
    "measuring_bed_screws": "Measuring bed screw positions",
    "measuring_vibrations": "Measuring printer vibrations",
    "pausing_print": "Pausing print",
    "preparing_print": "Preparing to print",
    "starting_print": "Starting print",
    "printing": "Printing",
    "paused_print": "Print paused",
    "completed_print": "Print finished",
    "cancelled_print": "Print cancelled",
    "failed_print": "Print failed",
    "probing_z": "Probing Z",
    "purging_filament": "Purging filament",
    "reheating_to_resume": "Reheating nozzle to resume",
    "resuming_print": "Resuming print",
    "returning_to_print": "Returning to the print",
    "soaking_bed": "Heat soaking the bed",
    "stabilizing_bed": "Stabilizing bed temperature",
    "unloading_filament": "Unloading filament",
    "waiting_for_nozzle": "Stabilizing nozzle temperature",
    "parking_toolhead": "Parking toolhead",
    "clearing_print": "Moving away from the print",
    "checking_bed": "Checking bed",
    "preparing_z": "Preparing Z",
    "calibrating_cutter": "Calibrating filament cutter",
    "moving_to_chute": "Moving to purge chute",
    "calibrating_cartographer": "Calibrating Cartographer",
    "pulling_filament": "Remove filament",
    "priming_filament": "Priming nozzle",
    "feeding_filament": "Feeding filament into nozzle",
    "flushing_leftover_filament": "Flushing leftover filament",
    "nozzle_heater_off": "Nozzle heater off",
    "waiting_for_temperature": "Waiting for temperature",
}


class Activity:
    def __init__(self, phase, message=None, foreground=False):
        self.foreground = foreground
        self.set(phase, message=message)

    def set(self, phase, duration=None, message=None, *, remaining=False):
        label = message or PRINTER_ACTIVITIES.get(phase)
        if (phase == 'soaking_bed' and duration
                and math.isfinite(duration) and duration > 0):
            seconds = math.ceil(duration)
            if remaining:
                minutes, seconds = divmod(seconds, 60)
                interval = (f'{minutes} min {seconds} sec' if minutes
                            else f'{seconds} sec')
                label = f'{label} — {interval} remaining'
            else:
                count, unit = seconds, 'second'
                if seconds % 60 == 0:
                    count, unit = seconds // 60, 'minute'
                suffix = '' if count == 1 else 's'
                label = f'{label} for {count} {unit}{suffix}'
        self.status = {'phase': phase, 'duration': duration, 'message': label}


def temperature_message(phase, temperature, qualifier=''):
    return f'{PRINTER_ACTIVITIES[phase]} to {temperature:g} °C{qualifier}'


def get_display(printer):
    display = printer.lookup_object('display_status', None)
    if isinstance(display, DisplayStatus):
        return display
    return None


@contextmanager
def activity(printer, phase, message=None, foreground=False):
    display = get_display(printer)
    if display is None:
        yield Activity(phase, message)
    else:
        with display.track_activity(phase, message, foreground) as current:
            yield current

class DisplayStatus:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.expire_progress = 0.
        self.progress = self.message = None
        self.activities = []
        self.notice = None
        self.nozzle_transition = None
        self.nozzle_off_until = 0.
        self.printer.register_event_handler('idle_timeout:printing',
                                            self.clear_notice)
        # Register commands
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('M73', self.cmd_M73)
        gcode.register_command('M117', self.cmd_M117)
        gcode.register_command(
            'SET_DISPLAY_TEXT', self.cmd_SET_DISPLAY_TEXT,
            desc=self.cmd_SET_DISPLAY_TEXT_help)
    @contextmanager
    def track_activity(self, phase, message=None, foreground=False):
        if phase == 'heating_nozzle' and any(
                item.status['phase'] == 'resuming_print'
                for item in self.activities):
            phase = 'reheating_to_resume'
        if phase in ('heating_nozzle', 'cooling_nozzle') and self.activities:
            parent_phase = self.activities[-1].status['phase']
            if parent_phase == 'cooling_nozzle_to_probe':
                phase = parent_phase
        self.notice = None
        current = Activity(phase, message, foreground)
        self.activities.append(current)
        try:
            yield current
        finally:
            self.activities.remove(current)

    def clear_notice(self, _print_time):
        self.notice = None

    def show_notice(self, phase, eventtime, message=None):
        self.notice = Activity(phase, message).status, eventtime + 15.

    def track_nozzle_target(self, heater, measured, previous, target, now):
        if previous == target:
            return
        self.nozzle_transition = None
        self.nozzle_off_until = 0.
        if not target:
            self.show_nozzle_off(now)
        elif abs(measured - target) > 2.:
            phase = 'heating_nozzle' if measured < target else 'cooling_nozzle'
            self.nozzle_transition = heater, target, phase

    def show_nozzle_off(self, eventtime):
        self.nozzle_transition = None
        self.nozzle_off_until = eventtime + 15.

    def nozzle_activity(self, eventtime):
        if eventtime < self.nozzle_off_until:
            return Activity('nozzle_heater_off').status
        if self.nozzle_transition is None:
            return None
        heater, target, phase = self.nozzle_transition
        measured, actual_target = heater.get_temp(eventtime)
        settled = (measured >= target - 2. if phase == 'heating_nozzle'
                   else measured <= target + 2.)
        if actual_target != target or settled:
            self.nozzle_transition = None
            return None
        return Activity(phase, temperature_message(phase, target)).status

    def get_activity(self, eventtime):
        nozzle = self.nozzle_activity(eventtime)
        for current in reversed(self.activities):
            if current.foreground:
                return current.status
        # CFS operations also run outside a G-Code command (e.g. job unload).
        box = self.printer.lookup_object('box', None)
        if box is not None:
            phase = box.get_activity()
            if phase:
                return Activity(phase).status
        if self.activities:
            return self.activities[-1].status
        if self.notice is not None and eventtime < self.notice[1]:
            return self.notice[0]
        return nozzle

    def get_status(self, eventtime):
        progress = self.progress
        if progress is not None and eventtime > self.expire_progress:
            idle_timeout = self.printer.lookup_object('idle_timeout')
            idle_timeout_info = idle_timeout.get_status(eventtime)
            if idle_timeout_info['state'] != "Printing":
                self.progress = progress = None
        if progress is None:
            progress = 0.
            sdcard = self.printer.lookup_object('virtual_sdcard', None)
            if sdcard is not None:
                progress = sdcard.get_status(eventtime)['progress']
        current = self.get_activity(eventtime)
        message = current.get('message') if current else None
        return {'progress': progress, 'message': message or self.message,
                'activity': current}
    def cmd_M73(self, gcmd):
        progress = gcmd.get_float('P', None)
        if progress is not None:
            progress = progress / 100.
            self.progress = min(1., max(0., progress))
            curtime = self.printer.get_reactor().monotonic()
            self.expire_progress = curtime + M73_TIMEOUT
    def cmd_M117(self, gcmd):
        msg = gcmd.get_raw_command_parameters() or None
        self.message = msg
    cmd_SET_DISPLAY_TEXT_help = "Set or clear the display message"
    def cmd_SET_DISPLAY_TEXT(self, gcmd):
        self.message = gcmd.get("MSG", None)

def load_config(config):
    return DisplayStatus(config)

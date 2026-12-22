# Module to handle M73 and M117 display status commands
#
# Copyright (C) 2018-2020  Kevin O'Connor <kevin@koconnor.net>
# Copyright (C) 2018  Eric Callahan <arksine.code@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

from contextlib import contextmanager


M73_TIMEOUT = 5.
ACTIVITY_COMMANDS = {
    'START_PRINT': 'preparing_print',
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
}

class Activity:
    def __init__(self, phase):
        self.set(phase)

    def set(self, phase, duration=None):
        self.status = {'phase': phase, 'duration': duration}


def get_display(printer):
    display = printer.lookup_object('display_status', None)
    if isinstance(display, DisplayStatus):
        return display
    return None


@contextmanager
def activity(printer, phase):
    display = get_display(printer)
    if display is None:
        yield Activity(phase)
    else:
        with display.track_activity(phase) as current:
            yield current

class DisplayStatus:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.expire_progress = 0.
        self.progress = self.message = None
        self.activities = []
        self.notice = None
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
    def track_activity(self, phase):
        if phase == 'heating_nozzle' and any(
                item.status['phase'] == 'resuming_print'
                for item in self.activities):
            phase = 'reheating_to_resume'
        if phase in ('heating_nozzle', 'cooling_nozzle') and self.activities:
            parent_phase = self.activities[-1].status['phase']
            if parent_phase == 'cooling_nozzle_to_probe':
                phase = parent_phase
        self.notice = None
        current = Activity(phase)
        self.activities.append(current)
        try:
            yield current
        finally:
            self.activities.remove(current)

    def clear_notice(self, _print_time):
        self.notice = None

    def show_notice(self, phase, eventtime):
        self.notice = Activity(phase).status, eventtime + 15.

    def get_activity(self, eventtime):
        # CFS operations also run outside a G-Code command (e.g. job unload).
        box = self.printer.lookup_object('box', None)
        if box is not None:
            phase = box.get_activity()
            if phase:
                return {'phase': phase, 'duration': None}
        if self.activities:
            return self.activities[-1].status
        if self.notice is not None and eventtime < self.notice[1]:
            return self.notice[0]
        return None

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
        return {'progress': progress, 'message': self.message,
                'activity': self.get_activity(eventtime)}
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

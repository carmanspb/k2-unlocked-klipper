# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 219259732+carmanspb@users.noreply.github.com
# Source: https://github.com/carmanspb/k2-unlocked-klipper
"""K2 SAVE_CONFIG backup retention settings."""


def load_config(config):
    backup_count = config.getint('backup_count', 2, minval=1)
    autosave = config.get_printer().lookup_object('configfile').autosave
    autosave.backup_count = backup_count
    return autosave

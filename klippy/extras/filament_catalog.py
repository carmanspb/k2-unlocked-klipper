# Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
# Source: https://github.com/carmanspb/k2-unlocked-klipper
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Load the K2 filament presets and CFS RFID index once at startup."""

import json
import logging
from pathlib import Path


class FilamentCatalog:
    def __init__(self):
        self.presets = {}
        self.rfid = {}
        self.manual_defaults = {}
        path = Path(__file__).with_suffix(".json")
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            presets, rfid, defaults = self._validate(data)
        except (OSError, ValueError, KeyError, TypeError):
            logging.exception("Unable to load filament catalog %s", path)
            return
        self.presets = presets
        self.rfid = rfid
        self.manual_defaults = defaults

    @staticmethod
    def _validate(data):
        if not isinstance(data, dict) or data.get("schema") != 1:
            raise ValueError("Unsupported filament catalog schema")
        presets, rfid, defaults = (
            data[key] for key in ("presets", "rfid", "manual_defaults")
        )
        if not all(isinstance(section, dict)
                   for section in (presets, rfid, defaults)):
            raise ValueError("Invalid filament catalog sections")
        for preset in presets.values():
            if not isinstance(preset, dict) or any(
                not isinstance(preset[key], str) or not preset[key].strip()
                for key in ("name", "material")
            ):
                raise ValueError("Invalid filament preset")
            target = preset["target_temp"]
            if type(target) is not int or not 170 <= target <= 350:
                raise ValueError("Invalid filament service temperature")
            if not isinstance(preset.get("brand", ""), str):
                raise ValueError("Invalid filament brand")
        for code, preset_id in rfid.items():
            if (len(code) != 5 or code.upper() != code
                    or preset_id not in presets):
                raise ValueError("Invalid RFID index entry")
        for material, preset_id in defaults.items():
            if presets[preset_id]["material"] != material:
                raise ValueError("Invalid manual filament default")
        return presets, rfid, defaults

    def normalize_code(self, value):
        code = str(value or "").strip().upper()
        if len(code) == 6 and code[1:] in self.rfid:
            return code[1:]
        return code

    def resolve_rfid(self, code):
        return self.presets.get(self.rfid.get(code))

    def family_defaults(self):
        return {
            family: {"target_temp": self.presets[preset_id]["target_temp"]}
            for family, preset_id in self.manual_defaults.items()
        }

    def get_status(self, eventtime):
        # Publish presets separately from live CFS status and the RFID index.
        return {"presets": self.presets}

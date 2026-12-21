# Copyright (C) 2026  36573259+Jacob10383@users.noreply.github.com
# Ported from Jacob10383/kalico at
# ae3c05e7449bfa6343ae26e9a7fe59dafed14350, klippy/extras/box_gcode.py.
# Modified for K2 Unlocked Klipper on 2026-12-05.
# Source for these modifications:
# https://github.com/carmanspb/k2-unlocked-klipper
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Read slicer tool usage, filament profiles, and purge settings."""

import math
import os
import re


STOCK_CFS_ERROR = (
    "[CFS]: This file uses stock Creality M8200 tool changes. "
    "Reslice with a profile that uses T commands for filament changes."
)
_STOCK_CFS = re.compile(rb"^[ \t]*(?:N\d+[ \t]*)?M8200(?=[ \tA-Z;*\r\n]|$)",
                        re.IGNORECASE | re.MULTILINE)


def read_metadata(path):
    limit = 1024 * 1024
    with open(path, "rb") as stream:
        offset = max(0, os.fstat(stream.fileno()).st_size - limit)
        header = stream.read(limit).rpartition(b"\n")[0] if offset else b""
        stream.seek(offset)
        footer = stream.read(limit)
    if offset:
        # Ignore a partial line at the beginning of the read.
        footer = footer.partition(b"\n")[2]
    sampled = header + b"\n" + footer
    fields = dict(
        re.findall(
            r"^;[ \t]*(filament used"
            r" \[mm\]|filament_colour|filament_type|filament_settings_id|"
            r"flush_volumes_matrix|nozzle_temperature|"
            r"nozzle_temperature_initial_layer|filament_max_volumetric_speed)"
            r"[ \t]*=[ \t]*([^\r\n]*)",
            sampled.decode("utf-8", errors="replace"),
            re.M,
        )
    )

    def numbers(key):
        try:
            values = [float(value) for value in fields.get(key, "").split(",")]
        except ValueError:
            return None
        return (
            values
            if all(math.isfinite(value) and value >= 0 for value in values)
            else None
        )

    profiles = {
        key: [
            value.strip().strip('"')
            for value in fields.get(key, "").split(";")
        ]
        for key in ("filament_colour", "filament_type", "filament_settings_id")
    }

    def profile(key, tool):
        values = profiles[key]
        return values[tool] if tool < len(values) else ""

    lengths = numbers("filament used [mm]") or []
    if len(lengths) > 256:
        lengths = []
    tools = [
        {
            "tool": tool,
            "color": profile("filament_colour", tool),
            "material": profile("filament_type", tool),
            "name": profile("filament_settings_id", tool),
        }
        for tool, length in enumerate(lengths)
        if length > 0
    ]
    volumes = numbers("flush_volumes_matrix") or []
    size = math.isqrt(len(volumes))
    matrix = (
        [volumes[i * size : (i + 1) * size] for i in range(size)]
        if size and size * size == len(volumes)
        else None
    )
    return {
        "stock_cfs_commands": _STOCK_CFS.search(sampled) is not None,
        "tools": tools,
        "matrix": matrix,
        "temp_print": numbers("nozzle_temperature"),
        "temp_initial_layer": numbers("nozzle_temperature_initial_layer"),
        "filament_max_volumetric_speed": numbers(
            "filament_max_volumetric_speed"
        ),
    }

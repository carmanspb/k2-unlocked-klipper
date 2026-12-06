# Entry point for the bundled optional Cartographer plugin.
# Loads the K2 fork of the Cartographer3D plugin bundled in lib/cartographer.
# https://github.com/carmanspb/cartographer3d-plugin-k2
# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
import sys
from pathlib import Path


def load_config(config):
    source = str(Path(__file__).resolve().parents[2] / "lib" / "cartographer")
    if source not in sys.path:
        sys.path.insert(0, source)
    try:
        from cartographer.extra import load_config as load_plugin
    except ModuleNotFoundError as exc:
        raise config.error(
            "Cartographer could not import '%s'. Install the optional "
            "Cartographer runtime dependencies in Klipper's Python environment."
            % (exc.name,)) from exc
    return load_plugin(config)

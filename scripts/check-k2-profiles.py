#!/usr/bin/env python3
# Copyright (C) 2026 Simon Petkov <219259732+carmanspb@users.noreply.github.com>
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Parse the deployed K2 model configurations and their includes offline."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "klippy"))
from configfile import ConfigFileReader


def main(config_dir):
    reader = ConfigFileReader()
    for model in ("k2-plus", "k2-pro"):
        profile = config_dir / (model + ".cfg")
        config = reader.build_fileconfig_with_includes(
            reader.read_config_file(str(profile)), str(profile))
        for section in ("printer", "mcu", "mcu nozzle_mcu"):
            if not config.has_section(section):
                raise ValueError("%s is missing [%s]" % (profile, section))
        print("Parsed %s and its includes" % profile.name)


if __name__ == "__main__":
    main(Path(sys.argv[1]))

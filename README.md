# K2 Unlocked — Klipper

Klipper host and controller integration for Creality K2 printers, developed as
part of [K2 Unlocked](https://github.com/carmanspb/k2-unlocked).

This repository is a fork of [upstream Klipper](https://github.com/Klipper3d/klipper).
It adds K2-specific hardware support while retaining upstream functionality
and history.

## Purpose

This component owns the Python extensions and any necessary Klipper core
changes for:

- Closed-loop motor communication, initialization and fault handling.
- CFS communication, filament operations and recovery.
- K2 probing and Z-alignment integration.
- Hardware feedback, monitoring and safety behavior.

Printer profiles, reusable G-code macros and configuration files are maintained
separately in
[k2-unlocked-config](https://github.com/carmanspb/k2-unlocked-config).
OS builds, interfaces, cameras and distribution updates belong to their
respective K2 Unlocked components.

See the [project structure](https://github.com/carmanspb/k2-unlocked/blob/main/docs/development/repository-layout.md)
for component responsibilities.

## Sources and attribution

Development draws on:

- **[Klipper](https://github.com/Klipper3d/klipper)** — the upstream foundation,
  created by Kevin O’Connor and maintained by its contributors.
- **[Jacob10383’s K2 Plus/Pro firmware](https://github.com/Jacob10383/k2-plus-custom-firmware)**
  and **[Kalico fork](https://github.com/Jacob10383/kalico)** — the primary
  references for K2 hardware protocols, motor control, CFS operations and recovery.
- **[K2-OpenKlipper](https://github.com/grant0013/K2-OpenKlipper)** by Grant
  Harkness / Hark Tech — a reference for adapting K2 hardware support to
  upstream Klipper.
- **K2 Unlocked research** — stock firmware inspection, device observations,
  compatibility analysis and validation.

Adapted code retains its copyright and license notices. Source commits and
local adaptations are documented in [K2 adaptation](docs/K2-adaptation/README.md).
Referencing an implementation does not mean that all of its features have
been incorporated or validated here.

## Development status

K2 support is under development. This repository does not yet provide a
complete, hardware-qualified K2 implementation.

## Relationship to K2 Unlocked

This repository supplies the Klipper component. The main
[K2 Unlocked repository](https://github.com/carmanspb/k2-unlocked) selects
compatible component versions and owns distribution assembly, installation,
updates and recovery.

## License

Klipper-derived code is distributed under the **GNU GPLv3**. See
[COPYING](COPYING) and individual source files for copyright and licensing
details.

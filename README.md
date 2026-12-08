![K2 Unlocked](https://raw.githubusercontent.com/carmanspb/k2-unlocked/main/assets/banner.png)

<h1 align="center"> K2 Unlocked • Klipper </h1>

Adaptation and improvements of mainstream Klipper for 
part of [K2 Unlocked](https://github.com/carmanspb/k2-unlocked).

This repository is a fork of [upstream Klipper](https://github.com/Klipper3d/klipper).
It adds K2-specific hardware support while retaining upstream functionality
and history.

## Relationship to K2 Unlocked

This repository supplies the Klipper component. The main
[K2 Unlocked repository](https://github.com/carmanspb/k2-unlocked) selects
compatible component versions and owns distribution assembly, installation,
updates and recovery.

Printer profiles, reusable G-code macros and configuration files are maintained
separately in
[k2-unlocked-config](https://github.com/carmanspb/k2-unlocked-config).

See the [project structure](https://github.com/carmanspb/k2-unlocked/blob/main/docs/development/repository-layout.md)
for component responsibilities.

## Sources and attribution

Implementation combines improvements I did for my own printer and some cherry-picked implementations from :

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

## Affiliation
K2 Unlocked  is an independent open-source project for Creality K2 printers.
Creality has no affiliation with K2 Unlocked and does not endorse it.
K2 Unlocked does not bundle proprietary Creality code, scripts, or binaries.
The printer's controllers and MCUs continue to run the Creality firmware already installed on them.

## License

Klipper-derived code is distributed under the **GNU GPLv3**. See
[COPYING](COPYING) and individual source files for copyright and licensing
details.

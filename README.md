<p align="center">
  <img src="https://raw.githubusercontent.com/carmanspb/k2-unlocked/main/assets/banner.png" alt="K2 Unlocked" width="830">
</p>

<p align="center">
  <a href="https://github.com/carmanspb/k2-unlocked-klipper/releases/latest"><img alt="K2 Klipper stable release" src="https://img.shields.io/github/v/release/carmanspb/k2-unlocked-klipper?filter=%21%2A-%2A&amp;label=K2%20stable&amp;color=238636"></a>
  &ensp;
  <a href="COPYING"><img alt="License GPL-3.0" src="https://img.shields.io/badge/License-GPL--3.0-0969DA?style=flat"></a>
  &ensp;
  <a href="https://github.com/sponsors/carmanspb"><img alt="Sponsor on GitHub" src="https://img.shields.io/badge/Sponsor%20Me!-white?style=social&amp;logo=github"></a>
  &ensp;
  <a href="https://ko-fi.com/k2unlocked"><img alt="Support K2 Unlocked on Ko-fi" src="https://img.shields.io/badge/Ko--fi-white?logo=kofi&amp;logoColor=F16061&amp;style=social"></a>
</p>

<h4 align="center">
  <a href="https://k2unlocked.org/install.html"><strong>Get K2 Unlocked</strong></a> &middot;
  <a href="https://k2unlocked.org/features/klipper/index.html">Klipper features</a> &middot;
  <a href="https://k2unlocked.org/features/performance-comparisons/index.html">Performance</a> &middot;
  <a href="https://k2unlocked.org/want-to-help.html">Contributing</a>
</h4>

### K2 Unlocked Klipper

K2 Klipper brings [upstream Klipper](https://github.com/Klipper3d/klipper)
to Creality K2 printers using their original motor controllers, PRTouch nozzle
sensor, and CFS. It includes K2-specific homing and print routines and supports
[Cartographer 3D probes](https://k2unlocked.org/cartographer.html).

See the [K2 Klipper feature guide](https://k2unlocked.org/features/klipper/index.html)
([Markdown source](https://github.com/carmanspb/k2-unlocked/blob/main/site/content/features/05-klipper/overview.md)).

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

The K2 work combines changes developed on my own printer with contributions and references from these projects:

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

## License

Klipper-derived code is distributed under the **GNU GPLv3**. See
[COPYING](COPYING) and individual source files for copyright and licensing
details.

## Affiliation

K2 Unlocked is an independent open-source project for Creality K2 printers.
Creality has no affiliation with K2 Unlocked and does not endorse it.
K2 Unlocked does not bundle proprietary Creality code, scripts, or binaries.
The printer's controllers and MCUs continue to run the Creality firmware already installed on them.

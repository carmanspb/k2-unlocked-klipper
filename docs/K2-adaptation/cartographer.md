# Cartographer V3 with PRTouch

K2 Unlocked Klipper includes the optional Cartographer V3 scanner plugin as
Python source. The plugin loads when the printer configuration enables
`[cartographer]`. A PRTouch-only printer can use the same Klipper source and
leave the Cartographer configuration disabled.

## Firmware assembly

Install the dependencies listed in `scripts/cartographer-requirements.txt` in
Klipper's Python environment for images offering Cartographer. The source
archive already includes the plugin under `lib/cartographer/` and its
configuration entry point under `klippy/extras/`. Assembly does not need the
Cartographer plugin wheel or the legacy userspace USB bridge.
SciPy is optional and is needed for faulty-region interpolation.

Use the native serial device for the selected Cartographer V3 USB probe. Set
`serial` in `[mcu cartographer]` to the actual persistent
`/dev/serial/by-id/` path on that machine. Keep the serial path, measured mount
offsets, and verified mesh bounds in printer-local configuration.

## Scanner configuration

Keep PRTouch as the registered probe and set `register_as_probe: False` in
`[cartographer]`. Use the Cartographer scan overlay and its commissioning
macros from [K2 Unlocked Config](https://github.com/carmanspb/k2-unlocked-config#existing-cartographer-scan-workflow).
The overlay refreshes the reference calibration before scanning with
`CARTOGRAPHER_SCAN_CALIBRATE METHOD=reference_runtime`. This uses the fitted
model for the current session without staging `SAVE_CONFIG` changes or
replacing the saved model. Commissioning uses `METHOD=reference` to stage
model changes for `SAVE_CONFIG`. Native probing remains available through
`BED_MESH_CALIBRATE METHOD=automatic`.

The scan uses the nozzle-contact Z reference established by PRTouch at the
configured mesh reference point. The plugin honors the configured travel
clearance around calibration and scan motion and includes the optimized grid
assignment and per-cell median calculation. Validate native USB connectivity,
reference repeatability, and scan clearance on the assembled printer before
using a new profile.

## Source and attribution

The bundled source is from
[carmanspb/cartographer3d-plugin-k2 at 2f0eafd2](https://github.com/carmanspb/cartographer3d-plugin-k2/tree/2f0eafd21c881253f4f70fa2cffb296d52e7c9f7).
It is based on the [Cartographer3D plugin](https://github.com/Cartographer3D/cartographer3d-plugin).
The mesh processing optimization was adapted from
[Jacob10383's Cartographer PR #533](https://github.com/Cartographer3D/cartographer3d-plugin/pull/533).
The plugin license is included with the source. The version module records
the pinned preview version for installations that load the source directly.

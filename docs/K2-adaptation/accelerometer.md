# Accelerometer compatibility

The ADXL345 adapter keeps upstream Klipper's sample decoding, clock regression,
batch API and resonance-testing interface. It selects response formats from the
connected MCU dictionary rather than assuming a firmware version.

Modern controllers use `sensor_bulk_status`, `sensor_bulk_data` and the native
`query_adxl345` command. Legacy controllers use the ADXL345 response formats
published in Klipper v0.11.0 and v0.12.0, including a scheduled start clock.
The legacy status adapter combines buffered samples with the hardware FIFO count
and translates overflow counters into upstream's bulk-reader fields. Stop waits
for the controller's status response after draining the FIFO. Unsupported response
combinations fail configuration rather than starting an unverified reader.

Jacob10383's Kalico implementation at
`ae3c05e7449bfa6343ae26e9a7fe59dafed14350` and Grant's K2-OpenKlipper were
examined as references. Their Kalico-specific lifecycle extensions are not needed
for this upstream interface. The legacy formats and FIFO accounting follow
[Klipper v0.11.0](https://github.com/Klipper3d/klipper/tree/v0.11.0),
`klippy/extras/adxl345.py` and `src/sensor_adxl345.c`.

## Verification

Software tests cover modern and legacy response selection, rejected incomplete
formats, legacy sample delivery through the upstream reader, bounded FIFO retries,
buffer validation, scheduled start and FIFO-draining stop.

The installed K2 controller dictionary and live signal have not been verified.
Hardware qualification must confirm the negotiated protocol, sensor identity,
axis mapping, sample rate, clock stability and overflow/error counts before
resonance measurements are accepted. Printer profiles belong in
`k2-unlocked-config`; no vibration measurement or movement is run by these tests.

## Stock K2 LIS2DW

Stock-protocol LIS2DW uses `[lis2dw_k2]` and
`accel_chip: lis2dw_k2` in `[resonance_tester]`. Its SPI pins and axis map belong
in the companion printer profile. `[lis2dw]` retains the upstream modern driver.

The K2 module is ported from Jacob's pinned LIS2DW compatibility shim, with
Grant's `lis2dw_k2.py` as a protocol cross-check. It uses upstream's complete
serial response format and batch/query helpers. It retains scheduled starts,
legacy clock synchronization and signed six-byte sample decoding. FIFO accounting
includes all six LIS2DW count bits, matching upstream's MCU implementation;
invalid counts and partial samples fail verification. Startup synchronization
failure requests a controller stop and clears queued samples.

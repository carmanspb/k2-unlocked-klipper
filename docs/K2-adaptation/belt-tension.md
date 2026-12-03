# K2 Plus belt tension recovery

## Automatic adjustment did not reach the target

Use the K2 Plus instructions in Creality's K2 Series Manual Tensioning
guide, listed under machine maintenance in the
[K2 Plus User Guide](https://wiki.creality.com/en/k2-flagship-series/k2-plus).
After manual adjustment, run `BELT_TENSION_STATUS` to check the affected belt.

## Calibration recovery

If Klipper reports missing or invalid calibration, switch back to Creality
firmware and follow the
[K2 Plus Belt Auto Tensioning Module Calibration Process](https://wiki.creality.com/en/k2-flagship-series/k2-plus/belt-auto-tension-calibration).
Use the Creality calibration firmware specified in that procedure. Once
calibration passes Creality's self-test, return to K2 Unlocked and run
`BELT_TENSION_STATUS` to verify the readings.

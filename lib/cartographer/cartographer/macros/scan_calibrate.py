from __future__ import annotations

import logging
from dataclasses import dataclass
from enum import Enum
from functools import partial
from math import isfinite
from typing import TYPE_CHECKING, final

from typing_extensions import assert_never, override

from cartographer.interfaces.printer import HomingAxis, Macro, MacroParams, Position, Toolhead
from cartographer.macros.fields import param, parse
from cartographer.macros.utils import retract_for_calibration
from cartographer.probe import Probe, ScanModel

if TYPE_CHECKING:
    from cartographer.interfaces.configuration import Configuration

    pass

logger = logging.getLogger(__name__)

DEFAULT_SCAN_MODEL_NAME = "default"


class ScanCalibrateMethod(Enum):
    TOUCH = "touch"
    MANUAL = "manual"
    REFERENCE = "reference"
    REFERENCE_RUNTIME = "reference_runtime"


@dataclass(frozen=True)
class ScanCalibrateParams:
    """Parameters for CARTOGRAPHER_CALIBRATE."""

    model: str = param("Model name", default=DEFAULT_SCAN_MODEL_NAME)
    method: ScanCalibrateMethod = param("Calibration method", default=ScanCalibrateMethod.MANUAL)


@final
class ScanCalibrateMacro(Macro):
    description = "Run the scan calibration"

    def __init__(
        self,
        probe: Probe,
        toolhead: Toolhead,
        config: Configuration,
    ) -> None:
        self._probe = probe
        self._toolhead = toolhead
        self._config = config

    @override
    def run(self, params: MacroParams) -> None:
        p = parse(ScanCalibrateParams, params)
        name = p.model.lower()
        self._probe.scan.check_coil()

        if p.method in (ScanCalibrateMethod.REFERENCE, ScanCalibrateMethod.REFERENCE_RUNTIME):
            return self._run_reference(name, persist=p.method == ScanCalibrateMethod.REFERENCE)

        if not all(self._toolhead.is_homed(axis) for axis in ("x", "y", "z")):
            msg = "Must home x, y and z before calibration"
            raise RuntimeError(msg)

        self._retract_for_travel()
        self._toolhead.move(
            x=self._config.bed_mesh.zero_reference_position[0],
            y=self._config.bed_mesh.zero_reference_position[1],
            speed=self._config.general.travel_speed,
        )
        self._toolhead.wait_moves()

        if p.method == ScanCalibrateMethod.TOUCH:
            return self._run_touch(name)
        elif p.method == ScanCalibrateMethod.MANUAL:
            return self._run_manual(name)

        assert_never(p.method)

    def _run_reference(self, name: str, *, persist: bool = True) -> None:
        """Calibrate against an external nozzle reference without redefining Z.

        The caller establishes nozzle contact as Z=0 at zero_reference_position.
        Homing and contact quality remain the external probe's responsibility.
        """
        axes: tuple[HomingAxis, ...] = ("x", "y", "z")
        if not all(self._toolhead.is_homed(axis) for axis in axes):
            msg = "Reference calibration requires x, y and z homed by the external probe"
            raise RuntimeError(msg)
        self._toolhead.wait_moves()
        pos = self._toolhead.get_position()
        reference = self._config.bed_mesh.zero_reference_position
        coil_x = reference[0] - self._config.general.x_offset
        coil_y = reference[1] - self._config.general.y_offset
        values = (*pos.as_tuple(), *reference, coil_x, coil_y, self._toolhead.get_gcode_z_offset())
        if not all(isfinite(value) for value in values):
            msg = "Reference calibration requires finite coordinates and offsets"
            raise RuntimeError(msg)
        if abs(self._toolhead.get_gcode_z_offset()) > 0.000001:
            msg = "Clear the G-code Z offset before reference calibration"
            raise RuntimeError(msg)
        if abs(pos.x - reference[0]) > 0.01 or abs(pos.y - reference[1]) > 0.01:
            msg = "Establish the external nozzle reference at zero_reference_position before calibration"
            raise RuntimeError(msg)
        targets: tuple[tuple[HomingAxis, float, float], ...] = (
            ("x", pos.x, coil_x),
            ("y", pos.y, coil_y),
            ("z", pos.z, pos.z),
        )
        for axis, start, target in targets:
            lower, upper = self._toolhead.get_axis_limits(axis)
            if not lower <= start <= upper or not lower <= target <= upper:
                msg = f"Reference calibration exceeds {axis} travel limits"
                raise RuntimeError(msg)
        z_min, z_max = self._toolhead.get_axis_limits("z")
        if z_min > 0.1 or z_max < 5.5:
            msg = "Reference calibration needs Z travel from 0.1 to 5.5 mm"
            raise RuntimeError(msg)

        # Preserve the external reference while positioning the coil.
        self._retract_for_travel()
        self._toolhead.move(x=coil_x, y=coil_y, speed=self._config.general.travel_speed)
        self._toolhead.wait_moves()
        self._calibrate(name, persist=persist)

    def _retract_for_travel(self) -> None:
        retract_for_calibration(
            self._toolhead, max(5.5, self._config.bed_mesh.horizontal_move_z), self._config.general.lift_speed
        )

    def _run_touch(self, name: str) -> None:
        trigger_pos = self._probe.perform_touch()
        pos = self._toolhead.get_position()
        self._toolhead.set_z_position(pos.z - trigger_pos)

        x_offset = self._config.general.x_offset
        y_offset = self._config.general.y_offset
        self._retract_for_travel()
        self._toolhead.move(x=pos.x - x_offset, y=pos.y - y_offset, speed=self._config.general.travel_speed)
        self._toolhead.wait_moves()

        self._calibrate(name)

    def _run_manual(self, name: str) -> None:
        _, z_max = self._toolhead.get_axis_limits("z")
        self._toolhead.set_z_position(z=z_max - 10)

        logger.info("Triggering manual probe, please bring nozzle to 0.1mm above the bed")

        self._toolhead.manual_probe(partial(self._handle_manual_probe, name))

    def _handle_manual_probe(self, name: str, pos: Position | None) -> None:
        if pos is None:
            self._toolhead.clear_z_homing_state()
            return

        coil_x = pos.x - self._config.general.x_offset
        coil_y = pos.y - self._config.general.y_offset
        clearance = max(5.5, self._config.bed_mesh.horizontal_move_z)
        targets: tuple[tuple[HomingAxis, float], ...] = (
            ("x", coil_x),
            ("y", coil_y),
            ("z", clearance),
        )
        for axis, target in targets:
            lower, upper = self._toolhead.get_axis_limits(axis)
            if not lower <= target <= upper:
                msg = f"Manual calibration exceeds {axis} travel limits"
                raise RuntimeError(msg)

        # TODO: Should this nozzle offset be customizable?
        # We assume the user will move the nozzle to 0.1mm above the bed
        self._toolhead.set_z_position(0.1)
        self._toolhead.move(z=clearance, speed=self._config.general.lift_speed)
        self._toolhead.wait_moves()
        self._toolhead.move(x=coil_x, y=coil_y, speed=self._config.general.travel_speed)
        self._toolhead.wait_moves()

        self._calibrate(name)

    def _calibrate(self, name: str, *, persist: bool = True) -> None:
        self._toolhead.move(z=5.5, speed=self._config.general.lift_speed)
        self._toolhead.wait_moves()

        with self._probe.scan.start_session() as session:
            session.wait_for(lambda samples: len(samples) > 50)
            self._toolhead.dwell(0.250)
            self._toolhead.move(z=0.1, speed=1)
            self._toolhead.dwell(0.250)
            self._toolhead.wait_moves()
            time = self._toolhead.get_last_move_time()
            session.wait_for(lambda samples: samples[-1].time >= time)
            count = len(session.items)
            session.wait_for(lambda samples: len(samples) >= count + 50)
        self._toolhead.move(z=5, speed=self._config.general.lift_speed)

        samples = session.get_items()
        logger.debug("Collected %d samples", len(samples))

        model = ScanModel.fit(name, samples, z_offset=0)
        logger.debug("Calibration complete")

        if not persist:
            self._probe.scan.load_session_model(self._config.prepare_scan_model(model))
            logger.info("Scan model '%s' calibrated for the current session only.", name)
            return

        self._config.save_scan_model(model)
        self._probe.scan.load_model(model.name)
        logger.info(
            "Scan model '%s' has been saved for the current session.\n"
            "The SAVE_CONFIG command will update the printer config file and restart the printer.",
            name,
        )

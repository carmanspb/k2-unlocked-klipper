# This file may be distributed under the terms of the GNU GPLv3 license.
"""Plan rear nozzle contacts and compare them with the local plate slope."""
import math
from typing import NamedTuple


MAX_SPREAD = .5


class Line(NamedTuple):
    left: float
    right: float
    y: float

    def points(self):
        return (self.left, (self.left + self.right) / 2., self.right)


class Scan(NamedTuple):
    original: Line
    flipped: Line
    far_y: float
    near_y: float
    tolerance: float
    depth: float


def _interior(center, low, high, y):
    # Keep the middle half of the symmetric span around the nominal center.
    radius = min(center - low, high - center) / 2.
    if radius > 0 and low < center - radius < center < center + radius < high:
        return Line(center - radius, center + radius, y)


def plan(probe, sequence, limits):
    zone = probe._extended_zone
    if zone is None or sequence is None or not probe.register_as_probe:
        return None
    if not probe.config.has_section("bed_mesh"):
        return None
    mesh = probe.config.getsection("bed_mesh")
    lower = mesh.getfloatlist("mesh_min", None, count=2, note_valid=False)
    upper = mesh.getfloatlist("mesh_max", None, count=2, note_valid=False)
    origin = mesh.getfloatlist("zero_reference_position", None, count=2,
                               note_valid=False)
    if lower is None or upper is None or origin != probe.home_xy:
        return None
    width, length = (2. * v for v in probe.home_xy)
    start, end = probe.scrub_x_start, probe.scrub_x_end
    low, high = probe.scrub_y_min, probe.scrub_y_max
    y = (low + high) / 2.
    # Use the configured mesh rectangle as a conservative subset of the
    # plate. Stay in machine coordinates even when a scanner is installed.
    near = upper[1]
    far = near - (y - near)
    if not all(map(math.isfinite, (*lower, *upper, width, length, start, end,
                                  low, high, probe.home_sample_range))):
        return None
    if not (0 < start < end < width and length < low < y < high
            and high <= zone.extended_y_max
            and max(lower[1], limits[1][0], 0.) < far < near < length
            and near <= min(limits[1][1], zone.standard_y_max)
            and limits[2][0] <= probe.z_position < sequence.clearance
            <= limits[2][1] and 0 < probe.home_sample_range
            and 0 < probe.scrub_no_tab_depth <= probe.scrub_tab_depth):
        return None
    # Exclude the overlap, and enforce the corridor even inside the Plus
    # standard Y envelope. Never move an unreachable center to a new site.
    left = max(zone.safe_x_min, limits[0][0], lower[0])
    right = min(zone.safe_x_max, limits[0][1], upper[0])
    center = (start + end) / 2.
    original = _interior(center, max(left, start, width - start),
                         min(right, end), y)
    flipped = _interior(width - center, max(left, width - end),
                        min(right, start, width - start), y)
    if original and flipped:
        return Scan(original, flipped, far, near, probe.home_sample_range,
                    probe.scrub_no_tab_depth)


def classify(scan, rows):
    """Compare each tap with bare plate extrapolated at the same X."""
    far, near, surface = rows
    tolerance = scan.tolerance
    # Keep the manual scrub's 0.5 mm endpoint guard. Reject curved rows or
    # incompatible local slopes before extrapolating one equal row spacing.
    if any(max(row) - min(row) > MAX_SPREAD
           or abs(row[1] - (row[0] + row[2]) / 2.) > tolerance
           for row in rows):
        return None
    slopes = [b - a for a, b in zip(far, near)]
    drops = [b + slope - z for b, slope, z in zip(near, slopes, surface)]
    # Apply the same endpoint spread guard across each local contact line.
    if any(max(column) - min(column) > MAX_SPREAD for column in zip(*rows)):
        return None
    if (max(slopes) - min(slopes) > tolerance
            or max(drops) - min(drops) > tolerance):
        return None
    if all(abs(d) <= tolerance for d in drops):
        return 'flat'
    # Bound the error in 2*near - far - surface by propagating the existing
    # contact tolerance through all three terms. No assumed pad thickness.
    if all(d > 4 * tolerance for d in drops):
        return 'recess'

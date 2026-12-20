# This file may be distributed under the terms of the GNU GPLv3 license.
"""Qualification and local height checks for automatic rear pad cleaning."""
import math
from typing import NamedTuple


class Line(NamedTuple):
    left: float
    right: float
    y: float

    def points(self):
        return (self.left, (self.left + self.right) / 2., self.right)


class Qualification(NamedTuple):
    original: Line
    flipped: Line
    far_y: float
    near_y: float
    tolerance: float
    min_drop: float
    max_drop: float
    max_age: float
    depth: float


# Only add measured, paired qualifications. Neither the manual tab deflection
# threshold nor the nominal tab coordinates establish a plate recess.
QUALIFIED = {}


def lookup(probe, sequence, limits):
    zone = probe._extended_zone
    if zone is None or sequence is None:
        return None
    size = 2. * probe.home_xy[0]
    start, end = probe.scrub_x_start, probe.scrub_x_end
    low, high = probe.scrub_y_min, probe.scrub_y_max
    key = (tuple(probe.home_xy), start, end, low, high,
           zone.standard_y_max, zone.extended_y_max,
           zone.safe_x_min, zone.safe_x_max, sequence.clearance,
           probe.z_position, probe.touch_temperature, probe.scrub_speed,
           probe.speed, probe.lift_speed, probe.sample_retract_dist,
           probe.home_travel_speed, sequence.probe_max_temperature)
    q = QUALIFIED.get(key)
    if q is None or not probe.register_as_probe:
        return None
    if not (all(map(math.isfinite, q[2:]))
            and 0 < q.far_y < q.near_y < min(size, zone.standard_y_max)
            and 0 < q.tolerance < q.min_drop < q.max_drop
            and 0 < q.depth <= probe.scrub_tab_depth
            and 0 < q.max_age < math.inf
            and limits[2][0] <= probe.z_position < sequence.clearance
            <= limits[2][1] and limits[1][0] <= q.far_y
            and q.near_y <= limits[1][1]):
        return None
    # Require both complete strokes inside the corridor, even where the
    # packaged Plus standard envelope extends beyond the nominal bed.
    left = max(zone.safe_x_min, limits[0][0], 0.)
    right = min(zone.safe_x_max, limits[0][1], size)
    for line in (q.original, q.flipped):
        if not (left < line.left < line.right < right
                and low < line.y < high <= zone.extended_y_max):
            return None
    # Exclude the overlap of the two nominal pad footprints.
    if (max(start, size - start) < q.original.left
            and q.original.right < end
            and size - end < q.flipped.left
            and q.flipped.right < min(start, size - start)):
        return q


def classify(q, line, rows):
    """Compare each tap with bare plate extrapolated at the same X."""
    far, near, surface = rows
    scale = (line.y - q.near_y) / (q.near_y - q.far_y)
    drops = [b + scale * (b - a) - z
             for a, b, z in zip(far, near, surface)]
    # Reject non-planar references and uneven strokes, including a single
    # outlier at the midpoint or incompatible local slopes.
    if any(max(row) - min(row) > .5
           or abs(row[1] - (row[0] + row[2]) / 2.) > q.tolerance
           for row in rows):
        return None
    slopes = [b - a for a, b in zip(far, near)]
    if (max(slopes) - min(slopes) > q.tolerance
            or max(drops) - min(drops) > q.tolerance
            or any(abs(slope) > .5 for slope in slopes)):
        return None
    if all(abs(d) <= q.tolerance for d in drops):
        return 'flat'
    if all(q.min_drop <= d <= q.max_drop for d in drops):
        return 'recess'

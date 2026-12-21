# This file may be distributed under the terms of the GNU GPLv3 license.
"""Plan a wipe on the configured rear cleaning pad."""
from typing import NamedTuple


MAX_SPREAD = .5


class Line(NamedTuple):
    left: float
    right: float
    y: float

    def points(self):
        return (self.left, (self.left + self.right) / 2., self.right)


def plan(probe, sequence, limits):
    zone = probe._extended_zone
    if zone is None or sequence is None or not probe.register_as_probe:
        return None
    width, length = (2. * v for v in probe.home_xy)
    start, end = probe.scrub_x_start, probe.scrub_x_end
    low, high = probe.scrub_y_min, probe.scrub_y_max
    y = (low + high) / 2.
    if not (0 < start < end < width
            and length < low <= y <= high <= zone.extended_y_max
            and limits[1][0] <= min(y, limits[1][1])
            and limits[2][0] <= probe.z_position < sequence.clearance
            <= limits[2][1] and probe.scrub_depth > 0.):
        return None
    # Use the same fraction of the strip on either side. Some corridors
    # allow a wider wipe on one side than its mirror can safely reach.
    corridor_min = max(zone.safe_x_min, limits[0][0])
    corridor_max = min(zone.safe_x_max, limits[0][1])
    left = max(start, corridor_min, width - corridor_max)
    right = min(end, corridor_max, width - corridor_min)
    if not left < (start + end) / 2. < right:
        return None
    if probe.scrub_pad_side == "left":
        left, right = width - right, width - left
    return Line(left, right, y)

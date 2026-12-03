# Copyright 2026 SESASR Group 203 (SIQUBro)
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.


"""The median filter must not let 0.0 readings (no return on LDS-02) erase valid rays."""

import math
import unittest

import numpy as np

from lab07_pkg.scan_utils import (
    ScanConfig,
    check_safety_stop,
    clean_scan_ranges,
    median3_filter,
)


N = 360
INC = 2.0 * math.pi / N


def _scan(fill):
    return np.full(N, fill, dtype=np.float64)


class TestZeroReadingsMedian(unittest.TestCase):
    """Zero readings are invalid: they must not take part in the median."""

    def test_valid_ray_between_zeros_is_kept(self):
        out = median3_filter([0.0, 0.3, 0.0], min_valid=0.05)
        self.assertAlmostEqual(out[1], 0.3)

    def test_zero_is_not_used_as_neighbor(self):
        out = median3_filter([0.0, 0.3, 0.31], min_valid=0.05)
        self.assertAlmostEqual(out[1], 0.3)  # next to a dropout: keep the value

    def test_obstacle_edge_next_to_zero_is_kept(self):
        out = median3_filter([0.0, 0.5, 4.8], min_valid=0.05)
        self.assertAlmostEqual(out[1], 0.5)

    def test_wall_edge_next_to_inf_still_filtered(self):
        out = median3_filter([0.435, 0.293, math.inf], min_valid=0.05)
        self.assertAlmostEqual(out[1], 0.435)

    def test_zero_center_is_left_invalid(self):
        out = median3_filter([0.3, 0.0, 0.31], min_valid=0.05)
        self.assertEqual(out[1], 0.0)  # dropped later by clean_scan_ranges

    def test_default_keeps_old_behavior(self):
        out = median3_filter([0.41, 0.286, 0.39])
        self.assertAlmostEqual(out[1], 0.39)

    def test_obstacle_between_zero_rays_still_triggers_stop(self):
        # Real LDS-02 pattern: obstacle rays alternate with 0.0 dropouts.
        cfg = ScanConfig(scan_median_filter=True, nan_policy='max', min_valid_range=0.05)
        ranges = _scan(3.0)
        ranges[0:7] = [0.25, 0.0, 0.25, 0.0, 0.25, 0.0, 0.25]
        hit, dist = check_safety_stop(ranges, 0.0, INC, 0.0, 3.5, 0.105, 0.20, cfg)
        self.assertTrue(hit)
        self.assertLess(dist, 0.305)

    def test_isolated_valid_ray_survives_cleaning(self):
        cfg = ScanConfig(scan_median_filter=True, nan_policy='max', min_valid_range=0.05)
        ranges = _scan(0.0)
        ranges[10] = 1.2
        valid, _, _ = clean_scan_ranges(ranges, 0.0, INC, 0.0, 3.5, cfg)
        self.assertIn(1.2, list(np.round(valid, 6)))


if __name__ == '__main__':
    unittest.main()

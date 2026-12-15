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


"""A noisy scan halts the robot at once but only confirmed readings end the run."""

import unittest

import numpy as np

from lab07_pkg.dwa import DWAConfig
from lab07_pkg.navigation import NavConfig, NavigationManager, RESULT_COLLISION, ScanData
from lab07_pkg.scan_utils import ScanConfig


def _scan(front):
    """Return a 2 m ring with a 10-ray wide object straight ahead at `front` [m]."""
    r = np.full(230, 2.0)
    r[110:120] = front
    return ScanData(
        ranges=r, angle_min=-np.pi, angle_increment=2 * np.pi / 230, range_min=0.12, range_max=3.5
    )


class TestSafetyConfirmScans(unittest.TestCase):
    """Stop zone radius is 0.285 m from the robot center (0.105 + 0.18)."""

    def _manager(self, confirm):
        mgr = NavigationManager(
            DWAConfig(dt=1.0 / 15.0, collision_tol=0.18, planning_margin=0.10),
            ScanConfig(),
            NavConfig(safety_confirm_scans=confirm),
        )
        self.assertTrue(mgr.set_goal(3.0, 0.0, 'odom')[0])
        return mgr

    def _feed(self, mgr, t, front):
        mgr.update_odom([0.0, 0.0, 0.0], [0.0, 0.0], stamp_sec=t)
        mgr.update_scan(_scan(front), stamp_sec=t, now_sec=t)
        return mgr.step(now_sec=t)

    def test_default_ends_on_first_reading(self):
        out = self._feed(self._manager(1), 0.1, 0.25)
        self.assertEqual(out.event, RESULT_COLLISION)

    def test_halts_at_once_and_ends_after_three_scans(self):
        mgr = self._manager(3)
        for k in (1, 2):
            out = self._feed(mgr, 0.1 * k, 0.25)
            self.assertIsNone(out.event)
            self.assertTrue(out.publish_cmd)
            self.assertEqual(out.cmd_vel, (0.0, 0.0))
        self.assertEqual(self._feed(mgr, 0.3, 0.25).event, RESULT_COLLISION)

    def test_repeated_ticks_on_one_scan_count_once(self):
        mgr = self._manager(3)
        self._feed(mgr, 0.1, 0.25)
        for k in range(5):
            self.assertIsNone(mgr.step(now_sec=0.1 + 0.01 * k).event)

    def test_clear_scan_resets_the_count(self):
        mgr = self._manager(3)
        for t, front in ((0.1, 0.25), (0.2, 0.25), (0.3, 1.5), (0.4, 0.25), (0.5, 0.25)):
            self.assertIsNone(self._feed(mgr, t, front).event)
        self.assertEqual(self._feed(mgr, 0.6, 0.25).event, RESULT_COLLISION)

    def test_invalid_value_rejected(self):
        with self.assertRaises(ValueError):
            NavConfig(safety_confirm_scans=0)


if __name__ == '__main__':
    unittest.main()

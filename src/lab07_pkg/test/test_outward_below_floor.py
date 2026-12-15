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


"""A robot between the hard stop and the band floor must be able to drive away."""

import math
import unittest

import numpy as np

from lab07_pkg.dwa import DWAConfig, DWAController

WALL_X = 0.32  # [m] hard stop at 0.305 m, band floor at 0.335 m (real_robot.yaml)


def _controller(enabled):
    return DWAController(DWAConfig(
        dt=1.0 / 15.0, sim_time=1.5, max_lin_vel=0.15, max_lin_acc=0.4, max_ang_acc=2.0,
        collision_tol=0.20, planning_margin=0.10, band_floor_buffer=0.03,
        heading_norm='absolute', obs_score_mode='free_ray', band_slack=0.02,
        outward_below_floor=enabled,
    ))


class TestOutwardBelowFloor(unittest.TestCase):
    """Wall in front of the start pose, robot inside the 3 cm gap."""

    wall = np.array([[WALL_X, y] for y in np.arange(-0.5, 0.51, 0.04)] + [[WALL_X, 0.0]])

    def _decide(self, enabled, yaw):
        return _controller(enabled).compute_cmd_detailed(
            [-2.0, 0.0], [0.0, 0.0, yaw], [0.0, 0.0], self.wall
        )

    def test_default_rejects_every_rollout(self):
        self.assertFalse(DWAConfig().outward_below_floor)
        self.assertTrue(self._decide(False, math.pi).all_colliding)

    def test_drives_away_when_facing_away(self):
        dec = self._decide(True, math.pi)
        self.assertFalse(dec.all_colliding)
        self.assertGreater(dec.cmd_vel[0], 0.0)

    def test_never_moves_closer_when_facing_the_wall(self):
        self.assertTrue(self._decide(True, 0.0).all_colliding)

    def test_no_effect_inside_the_stop_zone(self):
        ctl = _controller(True)
        dec = ctl.compute_cmd_detailed(
            [-2.0, 0.0], [0.02, 0.0, math.pi], [0.0, 0.0], self.wall
        )
        self.assertTrue(dec.all_colliding)


if __name__ == '__main__':
    unittest.main()

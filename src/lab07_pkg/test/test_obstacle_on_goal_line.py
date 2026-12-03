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


"""
Obstacle on the goal line (12/3 real-robot failure).

With the original scoring the robot never turns away from a box on the goal line: the
min-max heading term makes any deviation cost the full weight and the clearance term
rewards slowing down. The real-robot options (absolute heading, free-ray obstacle term)
must make the robot steer away while it is still far from the box.
"""

import math
import unittest

import numpy as np

from lab07_pkg.dwa import DWAConfig, DWAController


def _box_points(cx, cy, sx, sy, step=0.04):
    xs = np.arange(cx - sx / 2, cx + sx / 2 + 1e-9, step)
    ys = np.arange(cy - sy / 2, cy + sy / 2 + 1e-9, step)
    edge = [(x, cy - sy / 2) for x in xs] + [(x, cy + sy / 2) for x in xs]
    edge += [(cx - sx / 2, y) for y in ys] + [(cx + sx / 2, y) for y in ys]
    return np.asarray(edge, dtype=np.float64)


def _real_cfg(**over):
    base = dict(
        dt=1.0 / 15.0, sim_time=1.5, max_lin_vel=0.15, max_lin_acc=0.4, max_ang_acc=2.0,
        collision_tol=0.20, planning_margin=0.10,
    )
    base.update(over)
    return DWAConfig(**base)


NEW = dict(
    heading_norm='absolute', obs_score_mode='free_ray', free_ray_length=1.5,
    free_ray_margin=0.25, free_ray_blend=0.7, band_slack=0.02,
)


def _drive(cfg, obs, goal, steps=150):
    ctl = DWAController(cfg)
    pose = np.array([0.0, 0.0, 0.0])
    cmd = np.array([0.0, 0.0])
    max_w = 0.0
    for _ in range(steps):
        dec = ctl.compute_cmd_detailed(goal, pose, cmd, obs)
        cmd = dec.cmd_vel
        max_w = max(max_w, abs(float(cmd[1])))
        pose = pose + np.array([
            cmd[0] * math.cos(pose[2]) * cfg.dt,
            cmd[0] * math.sin(pose[2]) * cfg.dt,
            cmd[1] * cfg.dt,
        ])
    return pose, max_w


class TestObstacleOnGoalLine(unittest.TestCase):
    """Box straight ahead between the start and the goal."""

    goal = np.array([2.5, 0.0])
    obs = _box_points(1.3, 0.0, 0.3, 0.3)

    def test_original_scoring_drives_straight_at_the_box(self):
        pose, max_w = _drive(_real_cfg(), self.obs, self.goal)
        self.assertLess(abs(pose[1]), 0.05)      # never left the goal line
        self.assertLess(max_w, 0.05)

    def test_new_scoring_steers_around_the_box(self):
        pose, max_w = _drive(_real_cfg(**NEW), self.obs, self.goal, steps=300)
        self.assertGreater(max_w, 0.1)
        self.assertGreater(pose[0], 1.3)        # got past the box
        clearance = np.min(np.hypot(self.obs[:, 0] - pose[0], self.obs[:, 1] - pose[1]))
        self.assertGreater(clearance, 0.305)

    def test_free_ray_is_longer_when_heading_away_from_the_box(self):
        ctl = DWAController(_real_cfg(**NEW))
        straight = np.array([[[0.0, 0.0, 0.0]] * 2])
        away = np.array([[[0.0, 0.0, 0.0], [0.0, 0.0, math.radians(40)]]])
        f_straight = ctl.score_free_ray(straight, self.obs)[0]
        f_away = ctl.score_free_ray(away, self.obs)[0]
        self.assertLess(f_straight, 1.0)
        self.assertGreater(f_away, f_straight + 0.3)

    def test_defaults_keep_original_behaviour(self):
        cfg = DWAConfig()
        self.assertEqual(cfg.heading_norm, 'minmax')
        self.assertEqual(cfg.obs_score_mode, 'clearance')
        self.assertEqual(cfg.band_slack, 0.0)

    def test_invalid_options_rejected(self):
        with self.assertRaises(ValueError):
            DWAConfig(heading_norm='bad')
        with self.assertRaises(ValueError):
            DWAConfig(obs_score_mode='bad')
        with self.assertRaises(ValueError):
            DWAConfig(free_ray_blend=1.5)
        with self.assertRaises(ValueError):
            DWAConfig(band_slack=-0.1)


if __name__ == '__main__':
    unittest.main()

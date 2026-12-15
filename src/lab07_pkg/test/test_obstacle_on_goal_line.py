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

import ast
import dataclasses
import math
import os
import unittest

import numpy as np
import yaml

from lab07_pkg.dwa import DWAConfig, DWAController
from lab07_pkg.navigation import (
    NavConfig,
    NavigationManager,
    RESULT_COLLISION,
    RESULT_GOAL,
    RESULT_TIMEOUT,
    ScanData,
    StepOutput,
)
from lab07_pkg.scan_utils import ScanConfig

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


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


def _load_yaml_configs(yaml_filename, **overrides):
    """Load DWAConfig, ScanConfig, and NavConfig from a deployed YAML file."""
    path = os.path.join(PKG_ROOT, 'config', yaml_filename)
    with open(path, 'r', encoding='utf-8') as fh:
        params = dict(yaml.safe_load(fh)['dwa_node']['ros__parameters'])
    params.update(overrides)
    params['dt'] = 1.0 / float(params['control_rate'])

    def _build(cls):
        names = {f.name for f in dataclasses.fields(cls)}
        kw = {k: v for k, v in params.items() if k in names}
        if 'odom_origin_in_world' in kw:
            kw['odom_origin_in_world'] = tuple(kw['odom_origin_in_world'])
        return cls(**kw)

    return _build(DWAConfig), _build(ScanConfig), _build(NavConfig)


def _room_boxes():
    """Return a 6 x 5 m room enclosure around the origin."""
    return [
        (1.5, 3.0, 0.0, 7.0, 0.1),
        (1.5, -2.0, 0.0, 7.0, 0.1),
        (-2.0, 0.5, 0.0, 0.1, 5.1),
        (5.0, 0.5, 0.0, 0.1, 5.1),
    ]


def _box_clearance(px, py, boxes):
    """Return exact minimum Euclidean distance from (px, py) to box surfaces."""
    best = float('inf')
    for cx, cy, yaw, sx, sy in boxes:
        dx = px - cx
        dy = py - cy
        c = math.cos(-yaw)
        s = math.sin(-yaw)
        lx = dx * c - dy * s
        ly = dx * s + dy * c
        ex = max(abs(lx) - 0.5 * sx, 0.0)
        ey = max(abs(ly) - 0.5 * sy, 0.0)
        best = min(best, math.hypot(ex, ey))
    return best


def _simulate_scan(pose, boxes, scan_cfg, n_rays=120):
    """Simulate a 2D ray-OBB LaserScan matching the configured nan_policy."""
    rx, ry, ryaw = float(pose[0]), float(pose[1]), float(pose[2])
    cr, sr = math.cos(ryaw), math.sin(ryaw)
    ox = rx + scan_cfg.laser_offset_x * cr - scan_cfg.laser_offset_y * sr
    oy = ry + scan_cfg.laser_offset_x * sr + scan_cfg.laser_offset_y * cr

    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / float(n_rays)
    world_angles = ryaw + scan_cfg.laser_offset_yaw + angle_min + np.arange(n_rays) * angle_inc
    dx_w = np.cos(world_angles)
    dy_w = np.sin(world_angles)
    best_t = np.full(n_rays, np.inf, dtype=np.float64)

    for cx, cy, yaw, sx, sy in boxes:
        c, s = math.cos(-yaw), math.sin(-yaw)
        rel_x, rel_y = ox - cx, oy - cy
        ro_x = rel_x * c - rel_y * s
        ro_y = rel_x * s + rel_y * c
        rd_x = dx_w * c - dy_w * s
        rd_y = dx_w * s + dy_w * c
        hx, hy = 0.5 * sx, 0.5 * sy
        with np.errstate(divide='ignore', invalid='ignore'):
            tx1, tx2 = (-hx - ro_x) / rd_x, (hx - ro_x) / rd_x
            ty1, ty2 = (-hy - ro_y) / rd_y, (hy - ro_y) / rd_y
        has_x = np.abs(rd_x) > 1e-12
        has_y = np.abs(rd_y) > 1e-12
        in_x = np.abs(ro_x) <= hx
        in_y = np.abs(ro_y) <= hy
        tmin_x = np.where(has_x, np.minimum(tx1, tx2), np.where(in_x, -np.inf, np.inf))
        tmax_x = np.where(has_x, np.maximum(tx1, tx2), np.where(in_x, np.inf, -np.inf))
        tmin_y = np.where(has_y, np.minimum(ty1, ty2), np.where(in_y, -np.inf, np.inf))
        tmax_y = np.where(has_y, np.maximum(ty1, ty2), np.where(in_y, np.inf, -np.inf))
        t_enter = np.maximum(tmin_x, tmin_y)
        t_exit = np.minimum(tmax_x, tmax_y)
        hit = (t_exit >= np.maximum(t_enter, 0.0)) & (t_enter >= 0.0)
        best_t = np.minimum(best_t, np.where(hit, t_enter, np.inf))

    range_min = 0.0 if scan_cfg.nan_policy == 'max' else 0.12
    range_max = 3.5
    miss_val = np.nan if scan_cfg.nan_policy == 'max' else np.inf
    valid_min = max(range_min, 0.12)
    ranges = np.where((best_t >= valid_min) & (best_t <= range_max), best_t, miss_val)
    return ScanData(ranges=ranges, angle_min=angle_min, angle_increment=angle_inc,
                    range_min=range_min, range_max=range_max)


def _run_closed_loop(
    goal_xy,
    boxes,
    dwa_cfg,
    scan_cfg,
    nav_cfg,
    scan_rate_hz=10.0,
    n_rays=120,
    manager=None,
):
    """Run NavigationManager in closed loop and track full-trajectory safety metrics."""
    mgr = manager if manager is not None else NavigationManager(dwa_cfg, scan_cfg, nav_cfg)
    ok, msg = mgr.set_goal(goal_xy[0], goal_xy[1], 'odom')
    assert ok, msg

    pose = np.array([0.0, 0.0, 0.0], dtype=np.float64)
    vel = np.array([0.0, 0.0], dtype=np.float64)
    dt = dwa_cfg.dt
    scan_period = 1.0 / scan_rate_hz
    t_sim = 0.0
    next_scan_t = 0.0
    min_center_clr = _box_clearance(pose[0], pose[1], boxes)
    min_lidar_range = float('inf')
    max_abs_v = 0.0
    max_abs_w = 0.0
    result = None
    terminal_cmd_vel = None

    for _ in range(nav_cfg.max_num_steps + 2):
        mgr.update_odom(pose, vel, stamp_sec=t_sim)
        if t_sim + 1e-9 >= next_scan_t:
            scan = _simulate_scan(pose, boxes, scan_cfg, n_rays=n_rays)
            arr = np.asarray(scan.ranges, dtype=np.float64)
            valid = arr[np.isfinite(arr) & (arr >= scan_cfg.min_valid_range)]
            if valid.size > 0:
                min_lidar_range = min(min_lidar_range, float(np.min(valid)))
            mgr.update_scan(scan, stamp_sec=t_sim, now_sec=t_sim)
            next_scan_t += scan_period

        out = mgr.step(now_sec=t_sim)
        if out.event is not None:
            result = out.event
            terminal_cmd_vel = (float(out.cmd_vel[0]), float(out.cmd_vel[1]))
            break

        cmd_v, cmd_w = out.cmd_vel
        max_abs_v = max(max_abs_v, abs(float(cmd_v)))
        max_abs_w = max(max_abs_w, abs(float(cmd_w)))
        pose = np.array([
            pose[0] + cmd_v * math.cos(pose[2]) * dt,
            pose[1] + cmd_v * math.sin(pose[2]) * dt,
            pose[2] + cmd_w * dt,
        ], dtype=np.float64)
        vel = np.array([cmd_v, cmd_w], dtype=np.float64)
        min_center_clr = min(min_center_clr, _box_clearance(pose[0], pose[1], boxes))
        t_sim += dt

    if result is None:
        raise AssertionError(
            f'Closed-loop simulation exhausted {nav_cfg.max_num_steps + 2} ticks '
            f'without terminal event (step_count={mgr.step_count})'
        )

    final_dist = float(math.hypot(pose[0] - goal_xy[0], pose[1] - goal_xy[1]))
    return {
        'result': result,
        'terminal_cmd_vel': terminal_cmd_vel,
        'steps': mgr.step_count,
        'duration_s': mgr.step_count * dt,
        'final_dist': final_dist,
        'min_center_clearance': min_center_clr,
        'min_edge_clearance': min_center_clr - dwa_cfg.robot_radius,
        'min_lidar_range': min_lidar_range,
        'max_abs_v': max_abs_v,
        'max_abs_w': max_abs_w,
    }


class TestDeployedYamlGoalNavigation(unittest.TestCase):
    """Deployment-YAML regression tests for fixed-goal obstacle avoidance."""

    def test_yaml_configs_match_dwa_node_parameters(self):
        """Verify deployed YAMLs set expected scoring options and wire into dwa_node."""
        with open(os.path.join(PKG_ROOT, 'lab07_pkg', 'dwa_node.py'), 'r', encoding='utf-8') as fh:
            node_tree = ast.parse(fh.read())
        defaults_keys = set()
        get_keys = set()
        for node in ast.walk(node_tree):
            if isinstance(node, ast.Assign):
                for tgt in node.targets:
                    if (isinstance(tgt, ast.Name) and tgt.id == 'defaults'
                            and isinstance(node.value, ast.Dict)):
                        defaults_keys = {k.value for k in node.value.keys}
            if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                    and node.func.id == 'get' and node.args
                    and isinstance(node.args[0], ast.Constant)):
                get_keys.add(node.args[0].value)

        for fname in ('real_robot.yaml', 'sim.yaml'):
            with open(os.path.join(PKG_ROOT, 'config', fname), 'r', encoding='utf-8') as fh:
                params = yaml.safe_load(fh)['dwa_node']['ros__parameters']
            self.assertEqual(params['heading_norm'], 'absolute')
            self.assertEqual(params['obs_score_mode'], 'free_ray')
            self.assertAlmostEqual(float(params['free_ray_margin']), 0.10, places=6)
            self.assertAlmostEqual(float(params['band_slack']), 0.02, places=6)
            self.assertTrue(params['goal_escape'])
            self.assertTrue(params['enable_recovery_spin'])
            yaml_keys = set(params.keys()) - {'use_sim_time'}
            self.assertEqual(yaml_keys - defaults_keys, set())
            self.assertEqual(yaml_keys - get_keys, set())

        with open(os.path.join(PKG_ROOT, 'launch', 'dwa.launch.py'), 'r', encoding='utf-8') as fh:
            launch_text = fh.read()
        self.assertIn('sim.yaml', launch_text)
        self.assertIn('real_robot.yaml', launch_text)

    def test_real_yaml_avoids_center_and_offset_boxes_and_reaches_goal(self):
        """Verify real_robot.yaml clears center and left/right offset boxes to the goal."""
        dwa_cfg, scan_cfg, nav_cfg = _load_yaml_configs('real_robot.yaml')
        stop_radius = dwa_cfg.robot_radius + dwa_cfg.collision_tol
        goal = (2.5, 0.0)
        for offset in (0.0, 0.15, -0.15):
            boxes = _room_boxes() + [(1.3, offset, 0.0, 0.3, 0.3)]
            res = _run_closed_loop(goal, boxes, dwa_cfg, scan_cfg, nav_cfg, scan_rate_hz=10.0)
            self.assertEqual(res['result'], RESULT_GOAL, f'offset={offset}: {res}')
            self.assertLess(res['final_dist'], nav_cfg.goal_dist_tol)
            self.assertGreaterEqual(res['min_center_clearance'], stop_radius)
            self.assertGreaterEqual(res['min_edge_clearance'], dwa_cfg.collision_tol)
            self.assertLessEqual(res['max_abs_v'], dwa_cfg.max_lin_vel + 1e-9)
            self.assertLessEqual(res['max_abs_w'], dwa_cfg.max_ang_vel + 1e-9)

    def test_real_1203_baseline_stalls_before_center_box(self):
        """Verify real-1203 scoring settings stall short of the goal without colliding."""
        dwa_cfg, scan_cfg, nav_cfg = _load_yaml_configs(
            'real_robot.yaml',
            heading_norm='minmax',
            obs_score_mode='clearance',
            band_slack=0.0,
            goal_escape=False,
            enable_recovery_spin=False,
        )
        boxes = _room_boxes() + [(1.3, 0.0, 0.0, 0.3, 0.3)]
        res = _run_closed_loop((2.5, 0.0), boxes, dwa_cfg, scan_cfg, nav_cfg, scan_rate_hz=10.0)
        self.assertEqual(res['result'], RESULT_TIMEOUT)
        self.assertGreater(res['steps'], nav_cfg.max_num_steps)
        self.assertEqual(res['terminal_cmd_vel'], (0.0, 0.0))
        self.assertGreater(res['final_dist'], 1.0)
        self.assertGreaterEqual(
            res['min_center_clearance'], dwa_cfg.robot_radius + dwa_cfg.collision_tol
        )

    def test_open_path_and_narrow_corridor_with_deployed_yamls(self):
        """Verify unobstructed path and 1.0 m narrow corridor succeed under both YAMLs."""
        dwa_real, scan_real, nav_real = _load_yaml_configs('real_robot.yaml')
        res_open = _run_closed_loop(
            (2.5, 0.0), _room_boxes(), dwa_real, scan_real, nav_real, scan_rate_hz=10.0
        )
        self.assertEqual(res_open['result'], RESULT_GOAL)
        self.assertGreater(res_open['min_center_clearance'], 1.0)

        corridor = [
            (1.5, 0.55, 0.0, 5.0, 0.1),
            (1.5, -0.55, 0.0, 5.0, 0.1),
            (-1.0, 0.0, 0.0, 0.1, 1.2),
            (4.0, 0.0, 0.0, 0.1, 1.2),
        ]
        for fname, rate in (('real_robot.yaml', 10.0), ('sim.yaml', 5.0)):
            dwa_c, scan_c, nav_c = _load_yaml_configs(fname)
            res_cor = _run_closed_loop((3.0, 0.0), corridor, dwa_c, scan_c, nav_c, rate)
            self.assertEqual(res_cor['result'], RESULT_GOAL, f'{fname}: {res_cor}')
            self.assertGreaterEqual(
                res_cor['min_center_clearance'], dwa_c.robot_radius + dwa_c.collision_tol
            )

    def test_blocked_path_stops_safely_without_collision(self):
        """Verify a fully blocked corridor stops safely without collision or arrival."""
        dwa_cfg, scan_cfg, nav_cfg = _load_yaml_configs('real_robot.yaml')
        boxes = _room_boxes() + [(1.2, 0.5, 0.0, 0.1, 5.1)]
        res = _run_closed_loop((2.5, 0.0), boxes, dwa_cfg, scan_cfg, nav_cfg, scan_rate_hz=10.0)
        self.assertEqual(res['result'], RESULT_TIMEOUT)
        self.assertGreater(res['steps'], nav_cfg.max_num_steps)
        self.assertEqual(res['terminal_cmd_vel'], (0.0, 0.0))
        self.assertGreaterEqual(
            res['min_center_clearance'], dwa_cfg.robot_radius + dwa_cfg.collision_tol
        )
        self.assertGreaterEqual(res['min_edge_clearance'], dwa_cfg.collision_tol)

    def test_safety_stop_and_collision_lock_preserved_with_real_yaml(self):
        """Verify laser-offset safety stop and collision lock with real_robot.yaml."""
        dwa_cfg, scan_cfg, nav_cfg = _load_yaml_configs(
            'real_robot.yaml', safety_confirm_scans=1
        )
        mgr = NavigationManager(dwa_cfg, scan_cfg, nav_cfg)
        self.assertTrue(mgr.set_goal(2.5, 0.0, 'odom')[0])
        mgr.update_odom((0.0, 0.0, 0.0), (0.0, 0.0), stamp_sec=1.0)

        # Rear obstacle at LiDAR range 0.30 m -> center distance 0.332 m >= 0.305 m (safe)
        rear_ranges = [math.nan] * 36
        for idx in (0, 1, 2, 3, 35):
            rear_ranges[idx] = 0.30  # ray 0 is angle -pi (rear)
        for idx in range(12, 24):
            rear_ranges[idx] = 2.0
        mgr.update_scan(
            ScanData(rear_ranges, -math.pi, 2.0 * math.pi / 36, 0.0, 3.5),
            stamp_sec=1.0,
            now_sec=1.0,
        )
        out_rear = mgr.step(now_sec=1.0)
        self.assertIsNone(out_rear.event)
        self.assertFalse(mgr.collision_locked)

        # Front obstacle at LiDAR range 0.30 m -> center distance 0.268 m < 0.305 m (Collision)
        front_ranges = [math.nan] * 36
        for idx in range(16, 21):
            front_ranges[idx] = 0.30  # ray 18 is angle 0 (front)
        for idx in range(0, 8):
            front_ranges[idx] = 2.0
        mgr.update_scan(
            ScanData(front_ranges, -math.pi, 2.0 * math.pi / 36, 0.0, 3.5),
            stamp_sec=1.1,
            now_sec=1.1,
        )
        out_front = mgr.step(now_sec=1.1)
        self.assertEqual(out_front.event, RESULT_COLLISION)
        self.assertEqual(out_front.cmd_vel, (0.0, 0.0))
        self.assertTrue(mgr.collision_locked)
        self.assertFalse(mgr.set_goal(2.5, 0.0, 'odom')[0])

        ok_reset, _ = mgr.reset_navigation()
        self.assertTrue(ok_reset)
        self.assertFalse(mgr.collision_locked)
        self.assertTrue(mgr.set_goal(2.5, 0.0, 'odom')[0])

    def test_closed_loop_fails_when_manager_emits_no_terminal_event(self):
        """Verify _run_closed_loop fails explicitly when manager emits no terminal event."""
        class _SilentManager:
            """Test double whose step never emits a terminal event."""

            def __init__(self):
                """Initialize zero step counter."""
                self.step_count = 0

            def set_goal(self, _x, _y, _frame_id):
                """Accept any goal."""
                return True, 'accepted'

            def update_odom(self, _pose, _vel, stamp_sec=0.0):
                """Ignore odom updates."""

            def update_scan(self, _scan, stamp_sec=0.0, now_sec=0.0):
                """Ignore scan updates."""

            def step(self, now_sec=0.0):
                """Advance step count without emitting an event."""
                self.step_count += 1
                return StepOutput(cmd_vel=(0.0, 0.0), publish_cmd=True, event=None)

        dwa_cfg, scan_cfg, nav_cfg = _load_yaml_configs('real_robot.yaml', max_num_steps=5)
        with self.assertRaises(AssertionError):
            _run_closed_loop(
                (2.5, 0.0),
                _room_boxes(),
                dwa_cfg,
                scan_cfg,
                nav_cfg,
                manager=_SilentManager(),
            )

    def test_recovery_spin_turns_away_from_nearest_obstacle(self):
        """Verify recovery spin turns away from the nearest obstacle when all paths collide."""
        dwa_cfg, _, _ = _load_yaml_configs('real_robot.yaml')
        pose = np.array([0.0, 0.0, 0.0])
        vel = np.array([0.0, 0.0])
        goal = np.array([2.5, 0.0])

        dec_left = DWAController(dwa_cfg).compute_cmd_detailed(
            goal, pose, vel, np.array([[0.20, 0.25]])
        )
        self.assertTrue(dec_left.all_colliding)
        self.assertAlmostEqual(float(dec_left.cmd_vel[0]), 0.0, places=9)
        self.assertAlmostEqual(float(dec_left.cmd_vel[1]), -0.4, places=9)

        dec_right = DWAController(dwa_cfg).compute_cmd_detailed(
            goal, pose, vel, np.array([[0.20, -0.25]])
        )
        self.assertTrue(dec_right.all_colliding)
        self.assertAlmostEqual(float(dec_right.cmd_vel[0]), 0.0, places=9)
        self.assertAlmostEqual(float(dec_right.cmd_vel[1]), 0.4, places=9)

        dec_front = DWAController(dwa_cfg).compute_cmd_detailed(
            goal, pose, vel, np.array([[0.25, 0.0]])
        )
        self.assertTrue(dec_front.all_colliding)
        self.assertAlmostEqual(float(dec_front.cmd_vel[0]), 0.0, places=9)
        self.assertAlmostEqual(float(dec_front.cmd_vel[1]), 0.4, places=9)

    def test_recovery_spin_latches_direction_across_rear_obstacle_and_resets(self):
        """Verify recovery spin holds direction across +-pi and re-selects after safe step."""
        dwa_cfg, _, _ = _load_yaml_configs(
            'real_robot.yaml', outward_below_floor=False
        )
        goal = np.array([2.5, 0.0])

        # Exact rear obstacle crossing +-pi across 6 consecutive frames -> steady +0.4 rad/s
        ctl = DWAController(dwa_cfg)
        pose, vel = np.zeros(3), np.zeros(2)
        rear_obs = np.array([[-0.32, 0.0]])
        for _ in range(6):
            dec = ctl.compute_cmd_detailed(goal, pose, vel, rear_obs)
            vel = dec.cmd_vel
            self.assertTrue(dec.all_colliding)
            np.testing.assert_allclose(vel, [0.0, 0.4], atol=1e-9)
            pose[2] += vel[1] * dwa_cfg.dt

        # Rear-left obstacle -> steady -0.4 rad/s for 6 consecutive frames
        ctl_reset = DWAController(dwa_cfg)
        pose2, vel2 = np.zeros(3), np.zeros(2)
        rear_left = np.array([[-0.32, 0.02]])
        for _ in range(6):
            dec = ctl_reset.compute_cmd_detailed(goal, pose2, vel2, rear_left)
            vel2 = dec.cmd_vel
            self.assertTrue(dec.all_colliding)
            np.testing.assert_allclose(vel2, [0.0, -0.4], atol=1e-9)
            pose2[2] += vel2[1] * dwa_cfg.dt

        # Safe step clears latched direction so next independent episode re-selects
        dec_safe = ctl_reset.compute_cmd_detailed(goal, np.zeros(3), np.zeros(2), [])
        self.assertFalse(dec_safe.all_colliding)
        self.assertIsNone(ctl_reset.recovery_spin_dir)

        dec_right = ctl_reset.compute_cmd_detailed(
            goal, np.zeros(3), np.zeros(2), np.array([[0.20, -0.25]])
        )
        self.assertTrue(dec_right.all_colliding)
        np.testing.assert_allclose(dec_right.cmd_vel, [0.0, 0.4], atol=1e-9)

        dec_safe2 = ctl_reset.compute_cmd_detailed(goal, np.zeros(3), np.zeros(2), [])
        self.assertFalse(dec_safe2.all_colliding)
        dec_left = ctl_reset.compute_cmd_detailed(
            goal, np.zeros(3), np.zeros(2), np.array([[0.20, 0.25]])
        )
        self.assertTrue(dec_left.all_colliding)
        np.testing.assert_allclose(dec_left.cmd_vel, [0.0, -0.4], atol=1e-9)

    def test_follow_mode_preserves_upstream_recovery_spin_direction(self):
        """Verify follow mode keeps upstream +recovery_ang_vel behavior even for left obstacles."""
        dwa_cfg, _, _ = _load_yaml_configs('real_robot.yaml', follow_mode=True)
        ctl = DWAController(dwa_cfg)
        pose, vel = np.zeros(3), np.zeros(2)
        goal = np.array([2.5, 0.0])
        left_obs = np.array([[0.20, 0.25]])
        for _ in range(6):
            dec = ctl.compute_cmd_detailed(goal, pose, vel, left_obs)
            vel = dec.cmd_vel
            self.assertTrue(dec.all_colliding)
            np.testing.assert_allclose(vel, [0.0, 0.4], atol=1e-9)
            pose[2] += vel[1] * dwa_cfg.dt


if __name__ == '__main__':
    unittest.main()

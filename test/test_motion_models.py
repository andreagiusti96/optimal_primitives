import inspect
import json
from pathlib import Path
import sys
import unittest
import warnings
from types import SimpleNamespace
from unittest.mock import Mock

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np
from casadi import Function, vertcat

import omni_acc
import bicycle_acc
import unicycle_acc
from bicycle_acc import return_poses
from unicycle_acc import return_poses as return_unicycle_poses
from omni_acc import return_poses as return_omni_poses
from generate_optimal_primitives import read_config, validate_config
from optimal_generator import OptimalGenerator
from trajectory_generator import TrajectoryGenerator


class MotionModelTests(unittest.TestCase):
    models = {
        'bicycle': (bicycle_acc.return_poses, (1.0, 0.2, 0.1, 2.0, 0.97, 0.1), 5),
        'unicycle': (unicycle_acc.return_poses, (1.0, 0.2, 1.0, 0.1, 0.1), 5),
        'omni': (omni_acc.return_poses, (1.0, -1.0, 1.0, 0.1, 0.1), 6),
    }

    def test_infeasible_in_place_turns_do_not_stop_generation(self):
        path = SimpleNamespace(xs=np.zeros(2), ys=np.zeros(2), yaws=np.zeros(2))
        create_path = Mock(side_effect=[
            RuntimeError('infeasible left'), (path, 0.0),
            RuntimeError('infeasible right'), (path, 0.0), (path, 0.0),
        ])
        generator = OptimalGenerator.__new__(OptimalGenerator)
        generator.trajectory_generator = SimpleNamespace(_create_path=create_path)
        spanning_set = {0.0: [], 1.0: [], 2.0: []}

        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter('always')
            result = generator._add_in_place_turns(spanning_set)

        self.assertIs(result, spanning_set)
        self.assertEqual(create_path.call_count, 5)
        self.assertEqual([len(result[angle]) for angle in (0.0, 1.0, 2.0)], [0, 1, 2])
        self.assertTrue(result[1.0][0].parameters.left_turn)
        self.assertTrue(result[2.0][0].parameters.left_turn)
        self.assertFalse(result[2.0][1].parameters.left_turn)
        self.assertEqual(len(caught), 0)

    def test_in_place_turn_paths_match_heading_targets(self):
        def create_path(x, y, end_angle, start_angle):
            path = SimpleNamespace(
                xs=np.zeros(2), ys=np.zeros(2),
                yaws=np.array([start_angle, end_angle]),
            )
            return path, 0.0

        generator = OptimalGenerator.__new__(OptimalGenerator)
        generator.trajectory_generator = SimpleNamespace(_create_path=create_path)
        spanning_set = {0.0: [], 1.0: [], 2.0: []}

        result = generator._add_in_place_turns(spanning_set)

        for start_angle, left_angle, right_angle in (
            (0.0, 1.0, 2.0), (1.0, 2.0, 0.0), (2.0, 0.0, 1.0),
        ):
            left, right = result[start_angle]
            for trajectory, expected in ((left, left_angle), (right, right_angle)):
                self.assertEqual(trajectory.parameters.end_angle, expected)
                self.assertEqual(trajectory.path.yaws[-1], expected)

    def test_outputs_and_boundary_values(self):
        final_x, final_y, final_angle = 3.0, 0.75, np.arctan(0.5)
        for name, (solver, limits, state_size) in self.models.items():
            for start_kappa, end_kappa in (
                (None, None), (0.1, None), (None, 0.1), (0.1, 0.1),
            ):
                with self.subTest(model=name, start=start_kappa, end=end_kappa):
                    result = solver(
                        final_x, final_y, final_angle,
                        vertcat(*([0.0] * state_size)), *limits,
                        start_kappa, end_kappa,
                    )
                    self.assertIsInstance(result, tuple)
                    self.assertEqual(len(result), 5)
                    xs, ys, yaws, kappas, length = result
                    for values in (xs, ys, yaws, kappas):
                        self.assertEqual(np.ndim(values), 1)
                        self.assertGreater(len(values), 1)
                        self.assertEqual(len(values), len(xs))
                        self.assertTrue(np.isrealobj(values))
                        self.assertTrue(np.all(np.isfinite(values)))
                    self.assertTrue(np.isscalar(length))
                    self.assertTrue(np.isrealobj(length))
                    self.assertTrue(np.isfinite(length))
                    self.assertGreater(length, 0.0)
                    for actual, expected in (
                        (xs[0], 0.0), (ys[0], 0.0), (yaws[0], 0.0),
                        (xs[-1], final_x), (ys[-1], final_y),
                        (yaws[-1], final_angle),
                    ):
                        self.assertAlmostEqual(actual, expected, places=5)
                    if start_kappa is not None:
                        self.assertAlmostEqual(kappas[0], start_kappa, places=5)
                    if end_kappa is not None:
                        self.assertAlmostEqual(kappas[-1], end_kappa, places=5)

    def test_ackermann_does_not_require_angular_limits(self):
        path = Path(__file__).parent.parent / 'config_ackermann.json'
        config = json.loads(path.read_text())
        config.pop('max_ang_vel', None)
        config.pop('max_ang_acc', None)
        validate_config(config)
        config['turning_radius'] = config['wheelbase'] / np.tan(config['max_steer_ang'])
        TrajectoryGenerator(config)

    def test_ackermann_angular_limits_are_reported_as_unused(self):
        path = Path(__file__).parent.parent / 'config_ackermann.json'
        config = json.loads(path.read_text())
        config.update(max_ang_vel=1.0, max_ang_acc=0.1)
        with self.assertWarnsRegex(UserWarning, 'max_ang_acc.*max_ang_vel'):
            validate_config(config)

    def test_other_models_require_angular_limits(self):
        for model in ('diff', 'omni'):
            path = Path(__file__).parent.parent / f'config_{model}.json'
            for field in ('max_ang_vel', 'max_ang_acc'):
                with self.subTest(model=model, field=field):
                    config = json.loads(path.read_text())
                    del config[field]
                    with self.assertRaisesRegex(ValueError, field):
                        validate_config(config)

    def test_ackermann_trajectory_uses_updated_solver_signature(self):
        config = read_config(Path(__file__).parent.parent / 'config_forklift.json')
        generator = TrajectoryGenerator(config)
        trajectory = generator._calculate_trajectory(
            np.array([3.0, 0.75]), 0.0, np.arctan(0.5))
        self.assertIsNotNone(trajectory)

    def solve(self, start_kappa, end_kappa):
        return return_poses(
            3.0, 0.75, np.arctan(0.5), vertcat(0.0, 0.0, 0.0, 0.0, 0.0),
            1.0, 0.2, 0.1, 2.0, 0.97, 0.1,
            start_kappa, end_kappa,
        )[3]

    def test_bicycle_free_and_constrained_boundaries(self):
        for start_kappa, end_kappa in (
            (None, None), (0.1, None), (None, 0.1), (0.1, 0.1),
        ):
            with self.subTest(start=start_kappa, end=end_kappa):
                kappas = self.solve(start_kappa, end_kappa)
                if start_kappa is None:
                    self.assertGreater(abs(kappas[0]), 0.01)
                else:
                    self.assertAlmostEqual(kappas[0], start_kappa, places=5)
                if end_kappa is None:
                    self.assertGreater(abs(kappas[-1]), 0.01)
                else:
                    self.assertAlmostEqual(kappas[-1], end_kappa, places=5)


    def test_curvature_accounts_for_sideways_motion(self):
        curvature = Function('curvature',
                             [omni_acc.vx, omni_acc.vy, omni_acc.w,
                              omni_acc.vx_dot, omni_acc.vy_dot],
                             [omni_acc.k])
        self.assertAlmostEqual(float(curvature(0, 1, 0, -0.2, 0)), 0.2, places=5)
        self.assertAlmostEqual(float(curvature(0, 1, 1, 0, 0)), 1.0, places=5)
        self.assertEqual(float(curvature(0, 0, 1, 0, 0)), 0.0)

    def test_omni_free_and_constrained_boundaries(self):
        for start_kappa, end_kappa in (
            (None, None), (0.1, None), (None, -0.1), (0.1, -0.1), (None, None),
        ):
            with self.subTest(start=start_kappa, end=end_kappa):
                xs, ys, yaws, kappas, length = return_omni_poses(
                    3.0, 0.75, np.arctan(0.5),
                    vertcat(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                    1.0, -1.0, 1.0, 0.1, 0.1,
                    start_kappa, end_kappa,
                )
                self.assertEqual(len(xs), len(kappas))
                self.assertTrue(np.all(np.isfinite(kappas)))
                if start_kappa is not None:
                    self.assertAlmostEqual(kappas[0], start_kappa, places=5)
                if end_kappa is not None:
                    self.assertAlmostEqual(kappas[-1], end_kappa, places=5)

    def test_generator_uses_omni_curvature_and_handles_in_place_turn(self):
        config = read_config(Path(__file__).parent.parent / 'config_omni.json')
        generator = TrajectoryGenerator(config)
        path, length = generator._create_path(3.0, 0.75, np.arctan(0.5), 0.0, 0.1, -0.1)
        self.assertAlmostEqual(path.kappas[0], 0.1, places=5)
        self.assertAlmostEqual(path.kappas[-1], -0.1, places=5)
        self.assertGreater(length, 0.0)

        path, length = generator._create_path(0.0, 0.0, 0.5, 0.0)
        self.assertTrue(np.all(np.isfinite(path.kappas)))
        self.assertAlmostEqual(length, 0.0, places=5)
        self.assertAlmostEqual(path.yaws[-1], 0.5, places=5)


    def test_unicycle_free_and_constrained_boundaries(self):
        for start_kappa, end_kappa in (
            (None, None), (0.1, None), (None, 0.1), (0.1, 0.1),
            (-0.1, 0.1), (None, None),
        ):
            with self.subTest(start=start_kappa, end=end_kappa):
                kappas = return_unicycle_poses(
                    3.0, 0.75, np.arctan(0.5),
                    vertcat(0.0, 0.0, 0.0, 0.0, 0.0),
                    1.0, 0.2, 1.0, 0.1, 0.1,
                    start_kappa, end_kappa,
                )[3]
                if start_kappa is None:
                    self.assertGreater(abs(kappas[0]), 0.01)
                else:
                    self.assertAlmostEqual(kappas[0], start_kappa, places=5)
                if end_kappa is None:
                    self.assertGreater(abs(kappas[-1]), 0.01)
                else:
                    self.assertAlmostEqual(kappas[-1], end_kappa, places=5)


if __name__ == '__main__':
    unittest.main()
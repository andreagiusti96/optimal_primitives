import json
from pathlib import Path
import unittest

import numpy as np
from casadi import vertcat

from bicycle_acc import return_poses
from generate_optimal_primitives import read_config, validate_config
from trajectory_generator import TrajectoryGenerator


class BoundaryCurvatureTests(unittest.TestCase):
    def test_ackermann_does_not_require_angular_limits(self):
        path = Path(__file__).parent / 'config_ackermann.json'
        config = json.loads(path.read_text())
        config.pop('max_ang_vel', None)
        config.pop('max_ang_acc', None)
        validate_config(config)
        config['turning_radius'] = config['wheelbase'] / np.tan(config['max_steer_ang'])
        TrajectoryGenerator(config)

    def test_ackermann_angular_limits_are_reported_as_unused(self):
        path = Path(__file__).parent / 'config_ackermann.json'
        config = json.loads(path.read_text())
        config.update(max_ang_vel=1.0, max_ang_acc=0.1)
        with self.assertWarnsRegex(UserWarning, 'max_ang_acc.*max_ang_vel'):
            validate_config(config)

    def test_other_models_require_angular_limits(self):
        for model in ('diff', 'omni'):
            path = Path(__file__).parent / f'config_{model}.json'
            for field in ('max_ang_vel', 'max_ang_acc'):
                with self.subTest(model=model, field=field):
                    config = json.loads(path.read_text())
                    del config[field]
                    with self.assertRaisesRegex(ValueError, field):
                        validate_config(config)

    def test_ackermann_trajectory_uses_updated_solver_signature(self):
        config = read_config(Path(__file__).parent / 'config_forklift.json')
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

    def test_free_and_constrained_boundaries(self):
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


if __name__ == '__main__':
    unittest.main()
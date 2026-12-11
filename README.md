# Motion primitive generator based on optimal control

A Python library for generating time-optimal motion primitives.
These primitives can then be used in lattice-based path planners such as [Nav2 Smac Lattice](https://github.com/ros-navigation/navigation2/tree/main/nav2_smac_planner) or the Arena planner.

These motion primitives, unlike the classic ones from [Nav2 Lattice Primitive Generator](https://github.com/ros-navigation/navigation2/tree/main/nav2_smac_planner/lattice_primitives), also include the curvature associated with each pose, allowing their use in continuous-curvature planners.

Three motion models for AMRs are implemented:
- **Ackermann**: a bicycle model for steering-based vehicles.
- **Differential**: a unicycle model for differential-drive vehicles.
- **Omnidirectional**: a model supporting movement in any body-frame direction.

## Installation

Install the dependencies from the project root:

```bash
python -m pip install -r requirements.txt
```

The project has previously been tested with Python 3.8 and 3.10. Dependencies
are specified without upper version bounds, so compatible versions may depend
on the Python version and platform.

## Getting Started

Choose and edit a configuration file, then run from the project root:

```bash
python generate_optimal_primitives.py --config config_forklift.json --output outputs
```

Available examples are `config_ackermann.json`, `config_forklift.json`,
`config_diff.json`, and `config_omni.json`. The forklift configuration uses
the Ackermann model. Without arguments, the script uses `config_forklift.json`
and `outputs`.

For a selected model, output is written to
`outputs/<motion_model>_primitives_opt/<motion_model>_primitives_wcurv.json`;
plots are saved in the `figures` subdirectory. Existing files at those paths
are overwritten.

## Motion Models

- **Ackermann** (`ackermann`): bicycle model with linear velocity `v`, steering
	angle `delta`, and wheelbase `L`. Curvature is
	`(v / L) * tan(delta) / sqrt(v**2 + eps**2)`.
- **Differential** (`diff`): unicycle model with linear velocity `v` and angular
	velocity `w`. Curvature is `w / sqrt(v**2 + eps**2)`.
- **Omnidirectional** (`omni`): body-frame velocities `vx` and `vy` permit
	sideways motion independently of heading. With angular velocity `w` and
	body-frame accelerations `vx_dot` and `vy_dot`, path curvature is
	`(vx*vy_dot - vy*vx_dot + w*(vx**2 + vy**2)) / (vx**2 + vy**2 + eps**2)**1.5`.

> [!NOTE]
> The curvature expressions use regularization to remain finite near zero speed, where geometric path curvature is undefined.

## Parameters

Specify the motion model and its parameters in the JSON configuration file.


| Name | Type | Used for models | Description |
| --- | --- | --- | --- |
| `motion_model` | string | All | Selects `ackermann`, `diff`, or `omni`. |
| `grid_resolution` | number | All | Grid spacing; also determines the spatial threshold used to discard redundant trajectories. Unit: m. |
| `stopping_threshold` | integer | All | Maximum consecutive wavefront iterations without a new trajectory for each starting heading and curvature. |
| `max_wavefront_expansion` | integer | All | Maximum number of wavefront iterations for each starting heading and curvature. |
| `verbosity` | integer | All | Controls progress detail: `0` omits per-iteration details, `1` includes iteration summaries, and `2` also prints individual candidates. Some progress messages are always printed. |
| `num_of_headings` | integer | All | Number of discrete headings around a full turn. Use a multiple of 8; headings are not uniformly spaced. |
| `num_of_curvatures` | integer or null | All | Optional; defaults to `null`. `null` or `0` disables the discrete catalog; `1` selects `[0.0]`; larger values create a symmetric catalog up to `0.95 / turning_radius` in magnitude. Even values are increased by one. See the model-specific note below. |
| `curvature_tolerance` | number | All | Optional; defaults to `0.1`. Maximum absolute difference between a requested boundary curvature and the sampled boundary curvature; candidates exceeding it are rejected. Only checked when a target is specified. Unit: 1/m. |
| `curvature_mode` | string | All | Optional; defaults to `strict`. During JSON export, `strict` raises an error if a trajectory boundary curvature is absent from the output catalog; any other value skips that trajectory. |
| `max_vel` | number | All | Upper velocity bound. Omni applies it separately to both body-frame velocity components. Unit: m/s. |
| `min_vel` | number | All | Lower velocity bound. Omni applies it separately to both body-frame velocity components. Unit: m/s. |
| `max_lin_acc` | number | All | Maximum absolute linear acceleration. Omni applies it separately to both body-frame acceleration components. Unit: m/s^2. |
| `max_ang_vel` | number | Diff, Omni | Maximum absolute angular velocity. Unit: rad/s. |
| `max_ang_acc` | number | Diff, Omni | Maximum absolute angular acceleration. Unit: rad/s^2. |
| `turning_radius` | number | Diff, Omni | Radius used in wavefront initialization and curvature discretization. It is not enforced as a path-curvature bound by these solvers. For Ackermann it is derived as `wheelbase / tan(max_steer_ang)`; a supplied value is warned about and overwritten. Unit: m. |
| `wheelbase` | number | Ackermann | Distance between axles, used in the bicycle model and to derive the turning radius. Unit: m. |
| `max_steer_ang` | number | Ackermann | Maximum absolute steering angle, used in the bicycle model and to derive the turning radius. Unit: rad. |
| `max_steer_speed` | number | Ackermann | Maximum absolute steering rate. Unit: rad/s. |

The discrete curvature catalog supplies start and end targets to trajectory
generation. The Ackermann, differential, and omni solvers constrain supplied
targets. Sampled boundary curvatures are also checked against
`curvature_tolerance`. When the catalog is disabled, no boundary targets are
passed. The exported curvature catalog is built from generated trajectories, so
its size may differ from the configured `num_of_curvatures`.

## Output Format

The generated JSON contains:

| Field | Description |
| --- | --- |
| `version` | Generator version. |
| `date_generated` | Generation date in `YYYY-MM-DD` format. |
| `lattice_metadata` | Configuration values, generated `heading_angles`, `number_of_trajectories`, and the exported `curvatures` catalog and its `num_of_curvatures`. |
| `primitives` | List of generated motion primitives. |

Each primitive contains:

| Field | Description |
| --- | --- |
| `trajectory_id` | Sequential primitive identifier. |
| `start_angle_index`, `end_angle_index` | Indices into `lattice_metadata.heading_angles`. |
| `left_turn` | Turn-direction flag; straight trajectories use `true`. |
| `trajectory_radius` | Stored turning-radius metadata in meters; straight and in-place trajectories use zero. It is not necessarily the radius of the optimized path. |
| `trajectory_length` | Sum of distances between sampled positions, in meters. |
| `arc_length` | Radius metadata multiplied by heading difference, in meters. |
| `straight_length` | Stored length metadata in meters; for optimized trajectories this may be the total length, not a measured straight segment. |
| `poses` | Samples `[x, y, yaw, curvature]`, with positions in meters, yaw in radians, and curvature in 1/m. |
| `start_curvature`, `end_curvature` | Requested boundary targets when present; otherwise, sampled boundary curvatures. Targets can differ from samples within the configured tolerance. |
| `start_curvature_index`, `end_curvature_index` | Indices into `lattice_metadata.curvatures`. |

## Tests

From the project root, run:

```bash
python -m unittest discover -s test -v
```

## References

The heading discretization and lattice generation approach are based on the
[Nav2 lattice primitive generator](https://github.com/ros-navigation/navigation2/tree/main/nav2_smac_planner/lattice_primitives).

## Contacts

- Alejandro Gonzalez Garcia: alex.gonzalezgarcia@kuleuven.be / alexglzg97@gmail.com
- Andrea Giusti: andrea.giusti@flandersmake.be

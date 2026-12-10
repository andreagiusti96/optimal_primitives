# Motion primitive generator based on optimal control

Python library for generating Motion primitives. The main script generates a set of motion primitives based on optimal control. The trajectory cost  is time-based.

## Install  

The required python packages can be installed by running the following command: 

pip install -r requirements.txt 

It has been tested with Python versions 3.8 and 3.10.

## Getting Started 

Before running the main code, you can modify/edit the settings (i.e, maximum turning radius, maximum velocity, etc) in the file (config.json).  

As an example, you can run directly the file “generate_optimal_primitives.py”. The resulted motion primitives are saved in the file “output.json” and some pictures are stored in the ‘visualizations’ folder. 

## Parameters 

Specify the motion model and its parameters in the selected configuration file.

Missing required fields cause an error; unrecognized or model-inapplicable
fields produce a warning. Types below describe the expected values; the loader
does not validate their types or ranges. All fields are required unless marked
optional.

| Name | Type | Used for models | Description |
| --- | --- | --- | --- |
| `motion_model` | string | All | Selects `ackermann`, `diff`, or `omni`. |
| `grid_resolution` | number | All | Grid spacing; also determines the spatial threshold used to discard redundant trajectories. Unit: m. |
| `stopping_threshold` | integer | All | Maximum consecutive wavefront iterations without a new trajectory for each starting heading and curvature. |
| `max_wavefront_expansion` | integer | All | Maximum number of wavefront iterations for each starting heading and curvature. |
| `num_of_headings` | integer | All | Number of discrete headings around a full turn. Use a multiple of 8; headings are not uniformly spaced. |
| `num_of_curvatures` | integer or null | All | Optional; defaults to `null`. `null` or `0` disables the discrete catalog; `1` selects `[0.0]`; larger values create a symmetric catalog up to `0.95 / turning_radius` in magnitude. Even values are increased by one. See the model-specific note below. |
| `curvature_tolerance` | number | All | Optional; defaults to `0.1`. Maximum absolute difference between a requested boundary curvature and the sampled boundary curvature; candidates exceeding it are rejected. Only checked when a target is specified. Unit: 1/m. |
| `curvature_mode` | string | All | Optional; defaults to `strict`. During JSON export, `strict` raises an error if a trajectory boundary curvature is absent from the output catalog; any other value skips that trajectory. |
| `max_vel` | number | All | Upper velocity bound. Omni applies it separately to both body-frame velocity components. Unit: m/s. |
| `min_vel` | number | All | Lower velocity bound. Omni applies it separately to both body-frame velocity components. Unit: m/s. |
| `max_lin_acc` | number | All | Maximum absolute linear acceleration. Omni applies it separately to both body-frame acceleration components. Unit: m/s^2. |
| `max_ang_vel` | number | Diff, Omni | Maximum absolute angular velocity. Unit: rad/s. |
| `max_ang_acc` | number | Diff, Omni | Maximum absolute angular acceleration. Unit: rad/s^2. |
| `turning_radius` | number | Diff, Omni | Minimum turning radius, used in wavefront initialization and curvature discretization. For Ackermann it is derived as `wheelbase / tan(max_steer_ang)`; a supplied value is ignored. Unit: m. |
| `wheelbase` | number | Ackermann | Distance between axles, used in the bicycle model and to derive the turning radius. Unit: m. |
| `max_steer_ang` | number | Ackermann | Maximum absolute steering angle, used in the bicycle model and to derive the turning radius. Unit: rad. |
| `max_steer_speed` | number | Ackermann | Maximum absolute steering rate. Unit: rad/s. |

The discrete curvature catalog supplies start and end targets to trajectory
generation. The Ackermann solver enforces supplied targets. The differential
solver currently does not enforce them, and the Omni solver does not receive
them; their resulting boundary curvatures are still checked against
`curvature_tolerance`. When the catalog is disabled, no boundary targets are
passed, although the differential solver still penalizes nonzero angular
velocity at both boundaries. The output curvature catalog is built from
generated trajectories, so its reported size may differ from the configured
`num_of_curvatures`.

`curvature_weight`, `curvature_enabled`, `curvature_fallback_policy`,
`curvature_min`, and `curvature_max` are not used by the current generator and
produce warnings if supplied.


## Output file structure
The motion primitives are stored in the JSON output file as required by Nav2 smac planner and contains the following fields: 

**version** 

The version number of the lattice generator that created the output file 

**date_generated**

The date the output file was generated. Format: YYYY-MM-DD 

## Lattice_metadata 

A dictionary that contains information about the generated lattice. Most of this data comes from the config file used when generating the primitives. More information on each field is given in the Parameters section. Includes the following fields: 

- motion_model 

- turning_radius (meters) 

- grid_resolution (meters) 

- stopping_threshold 

- num_of_headings 

- heading_angles : A list of the heading angles (in radians) that are used in the primitives 

- number_of_trajectories : The total number of trajectories contained in the output file 

- max_vel

- min_vel

- max_ang_vel

- max_lin_acc

- max_ang_acc

- num_of_curvatures : Number of unique curvature values used as global catalog

- curvatures : Sorted list of unique curvature values used for index mapping

## Primitives 

A list of dictionaries where each dictionary represents an individual motion primitive. Each motion primitive contains the following fields: 

- trajectory_id : The id associated with the primitive 

- start_angle_index : The start angle of the primitive represented as an index for the heading_angle list given in the lattice_metadata 

- end_angle_index : The end angle of the primitive represented as an index for the heading_angle list given in the lattice_metadata 

- left_turn  : A boolean value that is true if the path curves to the left. Straight paths default to true.   

- trajectory_radius (meters) : The radius of the circle that was used to create the arc portion of a primitive. trajectory_radius is 0 if the primitive is purely a straight line 

- trajectory_length (meters) : The length of the primitive 

- arc_length (meters) : Arc_length is 0 if the primitive is a straight line or turn on the spot

- straight_length (meters) : The length of the straight line portion of a primitive. straight_length is 0 if the primitive is a pure arc. 
poses. *TODO*: this value is not currently used.

- poses : A list where each entry is a list containing four values: x, y, yaw (radians), and curvature (1/m)

- start_curvature : Curvature value at the first pose sample

- end_curvature : Curvature value at the last pose sample

- start_curvature_index : Index of start_curvature in lattice_metadata.curvatures

- end_curvature_index : Index of end_curvature in lattice_metadata.curvatures

Curvature-enabled output schema follows the same contract as `sample_primitives/ackermann_with_curvature.json`.

## Angle Discretization and Trajectory Generator 

More details in https://github.com/ros-planning/navigation2/tree/main/nav2_smac_planner/lattice_primitives 

## Contact
Any questions can be directed to:
- Alejandro Gonzalez Garcia: alex.gonzalezgarcia@kuleuven.be / alexglzg97@gmail.com

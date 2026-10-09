# Lab 3 — Group 7

ROS2 Humble package `lab03`: Part 3, Cartesian straight-line trajectory planning with a
trapezoidal velocity profile.

## Setup

Copy `lab03/` into `robotteknik/workspace/src/`, then inside the container:

```bash
colcon build --packages-select lab03 && source install/setup.bash
```

## Part 2 — Cartesian velocity controller

`my_simple_controllers/` is the course controller package with the new
`CartesianVelocityController` plugin (`src/cartesian_velocity_controller.cpp`). The lab 2
state controller is still in the package and unchanged. `franka_gazebo/` holds only the three
files changed in the course package `robot_models/franka_gazebo`:

| File | Change |
|---|---|
| `bringup/config/franka_controllers.yaml` | registers `cartesian_velocity_controller` and its parameters |
| `bringup/launch/franka_gz.launch.py` | spawns it instead of `joint_trajectory_controller` |
| `urdf/panda_arm.gazebo_ros2_control.xacro` | Panda starts in the "ready" pose (all-zero is singular) |

Copy `my_simple_controllers/` over `workspace/src/my_simple_controllers/` and the three files
over the same paths in `workspace/src/robot_models/franka_gazebo/`, then in the container:

```bash
colcon build --packages-select my_simple_controllers franka_gazebo && source install/setup.bash
ros2 launch franka_gazebo franka_gz.launch.py
```

The controller listens on `/cartesian_velocity_controller/cmd_vel` (`geometry_msgs/Twist`,
expressed in `world`, for the `panda_link7` origin) and starts with zero velocity. This is
what `line_planner.launch.py robot:=panda` sends by default.
It keeps the last command, so always send a zero twist to stop:

```bash
timeout 4 ros2 topic pub -r 10 /cartesian_velocity_controller/cmd_vel geometry_msgs/msg/Twist '{linear: {z: 0.05}}'; ros2 topic pub --once /cartesian_velocity_controller/cmd_vel geometry_msgs/msg/Twist '{}'
```

Parameters (in `franka_controllers.yaml`): `kp` (6 gains), `damping` (pseudo-inverse),
`integrate_q` (`true` tracks q by numerical integration instead of reading the joints).

## Interface with the Part 2 controller

`line_planner` sends `geometry_msgs/Twist` on `/cartesian_velocity_controller/cmd_vel`
(linear and angular velocity, expressed in `world`).
If the controller listens elsewhere, pass `cmd_topic:=<topic>` to `line_planner.launch.py`.

For testing without the Part 2 controller, `standin_controller` runs the same control law
(`q̇ = J⁺(Kp·e + ṗ_d)`) as a plain node on top of rrbot's forward velocity controller.

## Run

Panda with the Part 2 controller (two container shells):

```bash
ros2 launch franka_gazebo franka_gz.launch.py        # Panda + cartesian_velocity_controller
ros2 launch lab03 line_planner.launch.py robot:=panda
ros2 service call /plan_line lab03/srv/PlanLine "{use_current_pose: true, goal: {position: {x: 0.55, y: 0.3, z: 0.45}, orientation: {x: 0.9238795, y: -0.3826834, z: 0.0, w: 0.0}}, num_waypoints: 50, execute: true}"
```

rrbot with the stand-in controller:

```bash
ros2 launch lab03 standin_rrbot.launch.py            # rrbot + stand-in + planner (+ RViz)
ros2 service call /plan_line lab03/srv/PlanLine "{use_current_pose: true, goal: {position: {x: 0.83, y: 0.2, z: 3.21}}, keep_orientation: true, num_waypoints: 50, execute: true}"
```

Each execution writes a CSV to `workspace/logs/lab03/`.

| Script | Where | What |
|---|---|---|
| `scripts/run_experiments.py --robot panda\|rrbot` | container | waypoint, speed, rotation/singularity and out-of-reach runs |
| `scripts/plot_trajectory.py <csv>` | Mac | Cartesian and joint-space figures for one run |
| `scripts/compare_experiments.py <dir>` | Mac | `summary.md` and comparison figures |
| `scripts/plot_profile.py` | Mac | trapezoidal profile figure |

Results: `results/panda/` (Part 2 controller, used in the report) and `results/standin_rrbot/`
(stand-in controller on rrbot, earlier tests). The out-of-reach run leaves the controller's
desired pose away from the robot, so restart the robot launch after it.

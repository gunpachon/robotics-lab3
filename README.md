# Lab 3 — Group 7

ROS2 Humble package `lab03`: Part 3, Cartesian straight-line trajectory planning with a
trapezoidal velocity profile.

## Setup

Copy `lab03/` into `robotteknik/workspace/src/`, then inside the container:

```bash
colcon build --packages-select lab03 && source install/setup.bash
```

## Interface with the Part 2 controller

`line_planner` sends `geometry_msgs/Twist` on `/cartesian_velocity_controller/cmd_vel`
(linear and angular velocity, both expressed in `world`, for the `tool_link` origin).
If the controller listens elsewhere, pass `cmd_topic:=<topic>` to `line_planner.launch.py`.

Until the real controller is ready, `standin_controller` runs the same control law
(`q̇ = J⁺(Kp·e + ṗ_d)`) as a plain node on top of rrbot's forward velocity controller.

## Run

```bash
ros2 launch lab03 standin_rrbot.launch.py            # rrbot + stand-in + planner (+ RViz)
ros2 service call /plan_line lab03/srv/PlanLine "{use_current_pose: true, goal: {position: {x: 0.83, y: 0.2, z: 3.21}}, keep_orientation: true, num_waypoints: 50, execute: true}"
```

With the real controller, start the robot and controller as usual and run only
`ros2 launch lab03 line_planner.launch.py robot:=rrbot` (or `robot:=panda`).

Each execution writes a CSV to `workspace/logs/lab03/`.

| Script | Where | What |
|---|---|---|
| `scripts/run_experiments.py` | container | waypoint, speed, singularity and out-of-reach runs |
| `scripts/plot_trajectory.py <csv>` | Mac | Cartesian and joint-space figures for one run |
| `scripts/compare_experiments.py <dir>` | Mac | `summary.md` and comparison figures |

`results/standin_rrbot/` holds the experiment logs and figures recorded with the stand-in
controller. Rerun them with the real Part 2 controller for the final report.

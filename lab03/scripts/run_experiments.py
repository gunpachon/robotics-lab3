#!/usr/bin/env python3
"""Run the Part 3 experiments with line_planner and a Cartesian velocity controller.

Start the robot, controller and planner first, inside the container. Panda with the
Part 2 controller:
    ros2 launch franka_gazebo franka_gz.launch.py gui:=false
    ros2 launch lab03 line_planner.launch.py robot:=panda
rrbot with the stand-in controller (includes the planner):
    ros2 launch lab03 standin_rrbot.launch.py gui:=false
then, in another container shell:
    python3 src/lab03/scripts/run_experiments.py --robot panda

Each logged run is renamed to <log_dir>/experiments_<robot>/<name>.csv. Moves that
only bring the robot to the start of an experiment are not kept.
"""
import argparse
import math
import time
from pathlib import Path

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node

from lab03.srv import PlanLine


def quat_mul(a, b):
    """Hamilton product of quaternions given as (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def rot_z(angle):
    return (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))


# rrbot (y = 0.2 for the tool). Radial line from joint 1 (0, 1.95) at 30 deg from
# vertical: the reach is 1.9 m, at r = 1.899 m the arm is almost straight
# (q2 = 0.05 rad) and r = 1.98 m is out of reach.
def rrbot_radial(r, angle=math.radians(30)):
    return (r * math.sin(angle), 0.2, 1.95 + r * math.cos(angle))


# Panda: orientation of panda_link7 in the "ready" pose, in panda_link0
PANDA_READY = (0.9238795, -0.3826834, 0.0, 0.0)

ROBOTS = {
    "rrbot": {
        "home": (1.428, 0.2, 2.812),
        "line_end": (0.83, 0.2, 3.21),
        "orientation": None,  # rrbot cannot control its orientation: keep the start one
        "near_in": rrbot_radial(1.4),
        "near_out": rrbot_radial(1.899),
        "out_of_reach": rrbot_radial(1.98),
        "experiments": ["waypoints", "speed", "singularity", "unreachable"],
    },
    "panda": {
        "home": (0.307, 0.0, 0.697),
        "line_end": (0.55, 0.3, 0.45),
        "orientation": PANDA_READY,
        "rotated": quat_mul(rot_z(math.pi / 2), PANDA_READY),  # 90 deg about base z
        "near_in": (0.307, 0.0, 0.697),
        "out_of_reach": (1.0, 0.0, 0.45),
        "experiments": ["waypoints", "speed", "rotation", "unreachable"],
    },
}


class Runner(Node):
    def __init__(self, robot, log_dir):
        super().__init__("lab03_experiments")
        self.robot = ROBOTS[robot]
        self.log_dir = Path(log_dir)
        self.out_dir = self.log_dir / f"experiments_{robot}"
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.plan = self.create_client(PlanLine, "/plan_line")
        self.params = self.create_client(SetParameters, "/line_planner/set_parameters")
        for client in (self.plan, self.params):
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f"{client.srv_name} is not available, is the planner running?")

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def set_limits(self, velocity, acceleration):
        request = SetParameters.Request()
        for name, value in (("max_linear_velocity", velocity),
                            ("max_linear_acceleration", acceleration)):
            request.parameters.append(Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))))
        self.call(self.params, request)

    def move(self, goal, n=50, name=None, orientation=None):
        """Plan from the current pose to goal (x, y, z), execute, and wait for the log.

        orientation is a quaternion (x, y, z, w); by default the robot's own default
        orientation is used, or the start orientation is kept if it has none.
        """
        orientation = orientation or self.robot["orientation"]
        before = set(self.log_dir.glob("line_*.csv"))
        request = PlanLine.Request()
        request.use_current_pose = True
        p = request.goal.position
        p.x, p.y, p.z = goal
        o = request.goal.orientation
        if orientation is None:
            request.keep_orientation = True
            o.w = 1.0
        else:
            o.x, o.y, o.z, o.w = orientation
        request.num_waypoints = n
        request.execute = True
        response = self.call(self.plan, request)
        if not response.success:
            if "same" in response.message:
                return  # already there
            raise RuntimeError(response.message)
        print(f"  {name or 'setup move'}: {response.duration:.2f} s, {n} waypoints")

        # The planner writes the CSV after the motion plus its settle time
        deadline = time.time() + response.duration + 10.0
        while time.time() < deadline:
            new = set(self.log_dir.glob("line_*.csv")) - before
            if new:
                time.sleep(0.5)  # let the file finish writing
                log = new.pop()
                if name:
                    log.rename(self.out_dir / f"{name}.csv")
                else:
                    log.unlink()
                return
            time.sleep(0.2)
        raise RuntimeError("Timed out waiting for the planner log")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", choices=list(ROBOTS), default="rrbot")
    parser.add_argument("--log-dir", default="/home/ubuntu/ros2_ws/logs/lab03")
    parser.add_argument("--only", choices=["waypoints", "speed", "singularity", "rotation",
                                           "unreachable"])
    args = parser.parse_args()
    robot = ROBOTS[args.robot]
    selected = [e for e in robot["experiments"] if args.only in (None, e)]

    rclpy.init()
    runner = Runner(args.robot, args.log_dir)
    home, line_end = robot["home"], robot["line_end"]

    if "waypoints" in selected:
        print("Experiment: number of waypoints (0.2 m/s, 0.1 m/s^2)")
        runner.set_limits(0.2, 0.1)
        runner.move(home)
        for n in (3, 5, 10, 50):
            runner.move(line_end, n=n, name=f"waypoints_n{n:02d}")
            runner.move(home)

    if "speed" in selected:
        print("Experiment: speed limit (50 waypoints, acceleration = speed / 1 s)")
        runner.set_limits(0.2, 0.1)
        runner.move(home)
        for v in (0.1, 0.2, 0.4, 0.8):
            runner.set_limits(v, v)
            runner.move(line_end, name=f"speed_v{int(v * 100):03d}")
            runner.set_limits(0.2, 0.1)
            runner.move(home)

    if "rotation" in selected:
        print("Experiment: same line with a 90 deg rotation about the base z axis")
        runner.set_limits(0.2, 0.1)
        runner.move(home)
        runner.move(line_end, name="rotation_90deg", orientation=robot["rotated"])
        runner.move(home)

    if "singularity" in selected:
        print("Experiment: radial line towards the stretched-arm singularity (0.2 m/s)")
        runner.set_limits(0.2, 0.1)
        runner.move(robot["near_in"])
        runner.move(robot["near_out"], name="singularity_outward")
        runner.move(robot["near_in"], name="singularity_inward")
        runner.move(home)

    if "unreachable" in selected:
        # Last on purpose: the controller keeps integrating p_d past the reach, so
        # afterwards its p_d no longer matches the robot. Restart the robot after this.
        print("Experiment: goal outside the reach (0.2 m/s)")
        runner.set_limits(0.2, 0.1)
        runner.move(robot["near_in"])
        runner.move(robot["out_of_reach"], name="unreachable_outward")
        print("  Restart the robot launch before running more experiments.")

    runner.set_limits(0.2, 0.1)
    print(f"Done, logs are in {runner.out_dir}")
    runner.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

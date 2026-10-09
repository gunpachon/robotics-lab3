#!/usr/bin/env python3
"""Run the Part 3 experiments on rrbot with the stand-in (or real) controller.

Start the robot first, inside the container:
    ros2 launch lab03 standin_rrbot.launch.py gui:=false
then, in a second container shell:
    python3 src/lab03/scripts/run_experiments.py

Each logged run is renamed to <log_dir>/experiments/<name>.csv. Moves that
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

# Points in the x-z plane of rrbot (y = 0.2 for the tool)
HOME = (1.428, 2.812)
B = (0.83, 3.21)
# Radial line from joint 1 (0, 1.95) at 30 deg from vertical. The reach is 1.9 m:
# at r = 1.899 m the arm is almost straight (q2 = 0.05 rad), r = 1.98 m is out of reach.
J1 = (0.0, 1.95)


def radial(r, angle=math.radians(30)):
    return (J1[0] + r * math.sin(angle), J1[1] + r * math.cos(angle))


NEAR_IN = radial(1.4)
NEAR_OUT = radial(1.899)
OUT_OF_REACH = radial(1.98)


class Runner(Node):
    def __init__(self, log_dir):
        super().__init__("lab03_experiments")
        self.log_dir = Path(log_dir)
        self.out_dir = self.log_dir / "experiments"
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

    def move(self, goal, n=50, name=None):
        """Plan from the current pose to goal (x, z), execute, and wait for the log."""
        before = set(self.log_dir.glob("line_*.csv"))
        request = PlanLine.Request()
        request.use_current_pose = True
        request.keep_orientation = True
        request.goal.position.x, request.goal.position.y, request.goal.position.z = \
            goal[0], 0.2, goal[1]
        request.goal.orientation.w = 1.0
        request.num_waypoints = n
        request.execute = True
        response = self.call(self.plan, request)
        if not response.success:
            if "same" in response.message:
                return  # already there
            raise RuntimeError(response.message)
        label = name or "setup move"
        print(f"  {label}: {response.duration:.2f} s, {n} waypoints")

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
    parser.add_argument("--log-dir", default="/home/ubuntu/ros2_ws/logs/lab03")
    parser.add_argument("--only", choices=["waypoints", "speed", "singularity", "unreachable"])
    args = parser.parse_args()

    rclpy.init()
    runner = Runner(args.log_dir)

    if args.only in (None, "waypoints"):
        print("Experiment 1: number of waypoints (0.2 m/s, 0.1 m/s^2)")
        runner.set_limits(0.2, 0.1)
        runner.move(HOME)
        for n in (3, 5, 10, 50):
            runner.move(B, n=n, name=f"waypoints_n{n:02d}")
            runner.move(HOME)

    if args.only in (None, "speed"):
        print("Experiment 2: speed limit (50 waypoints, acceleration = speed / 1 s)")
        runner.move(HOME)
        for v in (0.1, 0.2, 0.4, 0.8):
            runner.set_limits(v, v)
            runner.move(B, name=f"speed_v{int(v * 100):03d}")
            runner.set_limits(0.2, 0.1)
            runner.move(HOME)

    if args.only in (None, "singularity"):
        print("Experiment 3: radial line towards the stretched-arm singularity (0.2 m/s)")
        runner.set_limits(0.2, 0.1)
        runner.move(NEAR_IN)
        runner.move(NEAR_OUT, name="singularity_outward")
        runner.move(NEAR_IN, name="singularity_inward")
        runner.move(HOME)

    if args.only in (None, "unreachable"):
        # Last on purpose: the controller keeps integrating p_d past the reach, so
        # afterwards its p_d no longer matches the robot. Restart the robot after this.
        print("Experiment 4: goal 8 cm outside the reach (0.2 m/s)")
        runner.set_limits(0.2, 0.1)
        runner.move(NEAR_IN)
        runner.move(OUT_OF_REACH, name="unreachable_outward")
        print("  Restart the robot launch before running more experiments.")

    runner.set_limits(0.2, 0.1)
    print(f"Done, logs are in {runner.out_dir}")
    runner.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

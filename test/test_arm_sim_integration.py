#!/usr/bin/env python3
"""Headless integration check: arm + MuJoCo sim via the canonical ROS 2 launch.

Requires ROS 2 Jazzy, a colcon workspace containing ik_arm and ik_sim, and the
project venv activated (or IK_SIM_PYTHON set). Run with:

    source /opt/ros/jazzy/setup.bash
    source <workspace>/install/setup.bash
    source .venv/bin/activate
    python test/test_arm_sim_integration.py

Checks:
  1. Canonical launch starts both ik_arm and ik_sim in physics mode (headless).
  2. A reachable IK action goal returns SUCCEEDED and moves /joint_states_sim.
  3. An unreachable goal returns ABORTED and does not move /joint_states_sim.
  4. Both processes stay alive after the failed goal.
"""

import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from ik_arm.action import ComputeIK


class SimProbe(Node):
    def __init__(self):
        super().__init__("ik_sim_integration_probe")
        self.client = ActionClient(self, ComputeIK, "/compute_ik")
        self.sim_state = None
        self.arm_state = None
        self.create_subscription(JointState, "/joint_states_sim", self._sim_cb, 10)
        self.create_subscription(JointState, "/joint_states", self._arm_cb, 10)

    def _sim_cb(self, msg):
        self.sim_state = list(msg.position)

    def _arm_cb(self, msg):
        self.arm_state = list(msg.position)


def wait_for(predicate, timeout, label):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {label}")


def send_goal(probe, xyz, timeout=30.0):
    goal = ComputeIK.Goal()
    goal.target_pose = Pose()
    goal.target_pose.position.x, goal.target_pose.position.y, goal.target_pose.position.z = xyz
    goal.target_pose.orientation.w = 1.0
    goal_future = probe.client.send_goal_async(goal)
    wait_for(lambda: goal_future.done(), 10.0, "goal response")
    goal_handle = goal_future.result()
    if goal_handle is None or not goal_handle.accepted:
        raise AssertionError("goal was rejected")
    result_future = goal_handle.get_result_async()
    wait_for(lambda: result_future.done(), timeout, "action result")
    return result_future.result()


def max_delta(a, b):
    if a is None or b is None or len(a) != len(b):
        return float("inf")
    return max(abs(x - y) for x, y in zip(a, b))


def wait_sim_stable(probe, tol=0.002, window=0.5, timeout=12.0):
    deadline = time.time() + timeout
    last = probe.sim_state
    stable_since = None
    while time.time() < deadline:
        time.sleep(0.1)
        current = probe.sim_state
        if current is None:
            continue
        if max_delta(current, last) < tol:
            if stable_since is None:
                stable_since = time.time()
            elif time.time() - stable_since >= window:
                return current
        else:
            stable_since = None
        last = current
    raise AssertionError("sim state did not settle")


def main():
    log_path = Path(tempfile.gettempdir()) / "ik_sim_integration.log"
    log_file = open(log_path, "w")
    proc = subprocess.Popen(
        [
            "ros2", "launch", "ik_sim", "ik_arm_with_mujoco.launch.py",
            "mode:=physics", "render_mode:=none",
        ],
        cwd=str(Path(__file__).resolve().parent.parent),
        stdout=log_file,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    rclpy.init()
    probe = SimProbe()
    executor = SingleThreadedExecutor()
    executor.add_node(probe)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        if not probe.client.wait_for_server(timeout_sec=20.0):
            raise AssertionError("compute_ik action server did not appear")
        wait_for(lambda: probe.sim_state is not None, 10.0, "/joint_states_sim")
        wait_for(lambda: probe.arm_state is not None, 10.0, "/joint_states")
        initial_sim = probe.sim_state[:]
        initial_arm = probe.arm_state[:]
        print(f"initial arm={[round(v, 4) for v in initial_arm]} "
              f"sim={[round(v, 4) for v in initial_sim]}")

        reachable = send_goal(probe, (0.45, 0.0, 0.75))
        print(f"reachable status={reachable.status} success={reachable.result.success} "
              f"pos_err={reachable.result.position_error:.6f} "
              f"orient_err={reachable.result.orientation_error:.6f}")
        if reachable.status != GoalStatus.STATUS_SUCCEEDED:
            raise AssertionError(f"expected SUCCEEDED, got status {reachable.status}")
        if not reachable.result.success:
            raise AssertionError("reachable goal result.success is false")

        wait_for(
            lambda: max_delta(probe.sim_state, initial_sim) > 0.05,
            10.0,
            "/joint_states_sim to move after reachable goal",
        )
        print(f"sim after reachable: {[round(v, 4) for v in probe.sim_state]} "
              f"max_delta={max_delta(probe.sim_state, initial_sim):.4f}")

        settled = wait_sim_stable(probe)
        print(f"sim settled: {[round(v, 4) for v in settled]}")

        unreachable = send_goal(probe, (5.0, 5.0, 5.0))
        print(f"unreachable status={unreachable.status} success={unreachable.result.success} "
              f"pos_err={unreachable.result.position_error:.6f} "
              f"orient_err={unreachable.result.orientation_error:.6f}")
        if unreachable.status != GoalStatus.STATUS_ABORTED:
            raise AssertionError(f"expected ABORTED, got status {unreachable.status}")
        if unreachable.result.success:
            raise AssertionError("unreachable goal reported success")

        time.sleep(1.5)
        after_sim = probe.sim_state[:]
        delta_after_failure = max_delta(after_sim, settled)
        print(f"sim after unreachable: {[round(v, 4) for v in after_sim]} "
              f"max_delta={delta_after_failure:.6f}")
        if delta_after_failure > 0.02:
            raise AssertionError(
                f"sim moved after unreachable goal abort (max_delta={delta_after_failure:.4f})")
        if proc.poll() is not None:
            raise AssertionError(f"launch exited unexpectedly with code {proc.returncode}")
        print("INTEGRATION CHECK PASSED")
        return 0
    except Exception:
        print(f"integration check failed; launch log: {log_path}", file=sys.stderr)
        raise
    finally:
        executor.shutdown()
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=5)
        log_file.close()


if __name__ == "__main__":
    sys.exit(main())

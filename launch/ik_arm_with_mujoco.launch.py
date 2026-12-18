#!/usr/bin/env python3
"""
One canonical launch file: starts ik_arm + MuJoCo sim together.

Usage (after sourcing ROS 2 Jazzy, the colcon workspace, and activating the
ik_sim project venv):
  ros2 launch ik_sim ik_arm_with_mujoco.launch.py
  ros2 launch ik_sim ik_arm_with_mujoco.launch.py mode:=physics
  ros2 launch ik_sim ik_arm_with_mujoco.launch.py mode:=visualize render_mode:=window

Modes:
  physics    (default) arm -> bridge -> /joint_commands -> MuJoCo physics
             -> /joint_states_sim. Headless with render_mode:=none.
  visualize  arm + MuJoCo visualizer mirroring /joint_states. No physics and
             no bridge.

The arm node's direct joint command input is remapped to /arm_joint_commands
in this combined launch so the bridge's /joint_commands cannot feed back into
the arm controller. The simulation backend always uses /joint_commands in and
/joint_states_sim out in physics mode.
"""
import os
import shutil
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def _default_python():
    """Prefer an explicit env override or an activated project venv."""
    override = os.environ.get("IK_SIM_PYTHON")
    if override:
        return override
    venv = os.environ.get("VIRTUAL_ENV")
    if venv:
        candidate = Path(venv) / "bin" / "python"
        if candidate.exists():
            return str(candidate)
    return shutil.which("python3.12") or sys.executable


def generate_launch_description():
    python_executable = _default_python()

    return LaunchDescription([
        # ── Arguments ────────────────────────────────────────
        DeclareLaunchArgument(
            "mode", default_value="physics",
            description="Simulation mode: physics (default) or visualize"),
        DeclareLaunchArgument(
            "render_mode", default_value="none",
            description="Render mode: none (headless) or window"),
        DeclareLaunchArgument(
            "python_executable", default_value=python_executable,
            description="Python interpreter for the ik_sim Python nodes"),
        DeclareLaunchArgument(
            "joint_commands_topic", default_value="/joint_commands",
            description="Sim physics input topic (Float64MultiArray)"),
        DeclareLaunchArgument(
            "joint_states_topic", default_value="/joint_states",
            description="Arm joint state topic mirrored in visualize mode"),
        DeclareLaunchArgument(
            "joint_states_sim_topic", default_value="/joint_states_sim",
            description="Sim physics output topic (JointState)"),
        DeclareLaunchArgument(
            "arm_joint_commands_topic", default_value="/arm_joint_commands",
            description="Direct joint command input for the arm in combined launch"),
        DeclareLaunchArgument(
            "joint_move_speed", default_value="0.08",
            description="Arm max joint speed (rad/s)"),
        DeclareLaunchArgument(
            "control_rate", default_value="100.0",
            description="Arm control loop rate (Hz)"),

        # ── IK arm node ──────────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("ik_arm"),
                    "launch", "ik_arm.launch.py",
                ])
            ),
            launch_arguments={
                "arm_joint_commands_topic": LaunchConfiguration(
                    "arm_joint_commands_topic"),
                "joint_move_speed": LaunchConfiguration("joint_move_speed"),
                "control_rate": LaunchConfiguration("control_rate"),
            }.items(),
        ),

        # ── MuJoCo sim backend ───────────────────────────────
        ExecuteProcess(
            cmd=[
                LaunchConfiguration("python_executable"),
                PathJoinSubstitution([
                    FindPackageShare("ik_sim"),
                    "scripts", "mujoco_sim_node.py",
                ]),
                "--ros-args",
                "-p", ["mode:=", LaunchConfiguration("mode")],
                "-p", ["render_mode:=", LaunchConfiguration("render_mode")],
                "-p", ["joint_commands_topic:=",
                       LaunchConfiguration("joint_commands_topic")],
                "-p", ["joint_states_topic:=",
                       LaunchConfiguration("joint_states_topic")],
                "-p", ["joint_states_sim_topic:=",
                       LaunchConfiguration("joint_states_sim_topic")],
            ],
            name="mujoco_sim_node",
            output="both",
            emulate_tty=True,
        ),

        # ── Arm -> sim command bridge (physics mode only) ────
        ExecuteProcess(
            cmd=[
                LaunchConfiguration("python_executable"),
                PathJoinSubstitution([
                    FindPackageShare("ik_sim"),
                    "scripts", "arm_to_sim_bridge.py",
                ]),
                "--ros-args",
                "-p", ["joint_states_topic:=",
                       LaunchConfiguration("joint_states_topic")],
                "-p", ["joint_commands_topic:=",
                       LaunchConfiguration("joint_commands_topic")],
            ],
            name="arm_to_sim_bridge",
            output="both",
            emulate_tty=True,
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration("mode"), "' == 'physics'",
            ])),
        ),
    ])

#!/usr/bin/env python3
"""
Launch file: starts ik_arm + MuJoCo sim node together.

Usage:
  ros2 launch ik_sim ik_arm_with_mujoco.launch.py mode:=physics

Arguments:
  mode             visualize | physics   (default: visualize)
  render_mode      none | offscreen | window  (default: none)
  joint_commands_topic   (default: /joint_commands)
  joint_states_topic     (default: /joint_states)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        # ── Arguments ────────────────────────────────────────
        DeclareLaunchArgument(
            "mode", default_value="visualize",
            description="Simulation mode: visualize or physics"),
        DeclareLaunchArgument(
            "render_mode", default_value="none",
            description="Render mode: none, offscreen, or window"),
        DeclareLaunchArgument(
            "joint_commands_topic", default_value="/joint_commands",
            description="Topic for joint position commands"),
        DeclareLaunchArgument(
            "joint_states_topic", default_value="/joint_states",
            description="Topic for joint state output"),

        # ── MuJoCo Sim Node ──────────────────────────────────
        ExecuteProcess(
            cmd=[
                "python3.12",
                PathJoinSubstitution([
                    FindPackageShare("ik_sim"),
                    "scripts", "mujoco_sim_node.py"
                ]),
                "--ros-args",
                "-p", f"mode:={LaunchConfiguration('mode')}",
                "-p", f"render_mode:={LaunchConfiguration('render_mode')}",
            ],
            name="mujoco_sim_node",
            output="both",
            emulate_tty=True,
        ),
    ])

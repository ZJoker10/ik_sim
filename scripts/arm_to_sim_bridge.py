#!/usr/bin/env python3
"""Relay the arm node's /joint_states into the MuJoCo physics backend.

The arm node keeps its own smooth joint state (published on /joint_states).
In physics mode the MuJoCo sim consumes Float64MultiArray commands on
/joint_commands. This small bridge maps JointState positions (by joint name)
to that command interface so an IK action goal moves both the arm state and
the simulated physics backend.

The arm node's own /joint_commands subscription is remapped in the combined
launch file so this relay cannot feed back into the arm controller.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class ArmToSimBridge(Node):
    """Bridge arm JointState output to sim Float64MultiArray joint commands."""

    def __init__(self):
        super().__init__("arm_to_sim_bridge")

        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("joint_commands_topic", "/joint_commands")
        self.declare_parameter(
            "joint_names",
            ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
        )

        joint_states_topic = self.get_parameter("joint_states_topic").value
        joint_commands_topic = self.get_parameter("joint_commands_topic").value
        self._joint_names = list(self.get_parameter("joint_names").value)

        self._publisher = self.create_publisher(
            Float64MultiArray, joint_commands_topic, 10
        )
        self._subscription = self.create_subscription(
            JointState, joint_states_topic, self._on_joint_state, 10
        )
        self._warned_missing = False

        self.get_logger().info(
            f"Bridge active: {joint_states_topic} -> {joint_commands_topic}"
        )

    def _on_joint_state(self, msg: JointState):
        positions = dict(zip(msg.name, msg.position))
        missing = [name for name in self._joint_names if name not in positions]
        if missing:
            if not self._warned_missing:
                self.get_logger().warn(
                    f"Waiting for joint state names {missing}; got {list(msg.name)}"
                )
                self._warned_missing = True
            return
        self._warned_missing = False
        command = Float64MultiArray()
        command.data = [float(positions[name]) for name in self._joint_names]
        self._publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = ArmToSimBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()

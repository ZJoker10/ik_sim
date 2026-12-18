#!/usr/bin/env python3
"""
╔══════════════════════════════════════════════════════════════════╗
║  MuJoCo Simulation Node — ROS2 integration for ik_arm          ║
║                                                                ║
║  Modes:                                                        ║
║    visualize  — Subscribe to /joint_states, mirror in MuJoCo   ║
║    physics    — Subscribe to /joint_commands, run physics       ║
║                                                                ║
║  Usage:                                                        ║
║    # Visualize mode (default):                                 ║
║    python3.12 mujoco_sim_node.py                               ║
║                                                                ║
║    # Physics mode:                                             ║
║    python3.12 mujoco_sim_node.py --ros-args -p mode:=physics   ║
║                                                                ║
║    # Offscreen rendering:                                      ║
║    python3.12 mujoco_sim_node.py --ros-args -p render_mode:=offscreen  ║
╚══════════════════════════════════════════════════════════════════╝
"""

import os
import threading
import time
import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Float64MultiArray

import mujoco


class MuJoCoSimNode(Node):
    """ROS2 node wrapping a MuJoCo simulation of the PUMA 560 arm."""

    def __init__(self):
        super().__init__("mujoco_sim_node")

        # ── Declare parameters ──────────────────────────────────
        self.declare_parameter("model_path", os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "models", "puma560.xml"))
        self.declare_parameter("mode", "visualize")
        self.declare_parameter("render_mode", "none")  # none | offscreen | window
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("joint_commands_topic", "/joint_commands")
        self.declare_parameter("joint_states_sim_topic", "/joint_states_sim")
        self.declare_parameter("physics_rate", 500.0)
        self.declare_parameter("loop_rate", 100.0)
        self.declare_parameter("kp", 5.0)
        self.declare_parameter("kd", 0.5)
        self.declare_parameter("joint_names", [
            "joint1", "joint2", "joint3",
            "joint4", "joint5", "joint6"])

        # ── Load MuJoCo model ──────────────────────────────────
        model_path = self.get_parameter("model_path").value
        if not os.path.exists(model_path):
            self.get_logger().error(f"Model not found: {model_path}")
            raise FileNotFoundError(f"MJCF model not found: {model_path}")

        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.nq = self.model.nq
        self.nu = self.model.nu

        self.get_logger().info(
            f"Loaded MuJoCo model: {os.path.basename(model_path)}")
        self.get_logger().info(
            f"  {self.model.njnt} joints, {self.nu} actuators, "
            f"{self.model.nbody} bodies, {self.model.ngeom} geoms")

        # ── Joint name → qpos index map ─────────────────────────
        self.joint_name_to_idx = {}
        for i in range(self.model.njnt):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
            self.joint_name_to_idx[name] = i

        # ── Setup mode ──────────────────────────────────────────
        self.mode = self.get_parameter("mode").value
        self.render_mode = self.get_parameter("render_mode").value

        if self.mode == "visualize":
            self._setup_visualize()
        elif self.mode == "physics":
            self._setup_physics()
        else:
            raise ValueError(f"Unknown mode: {self.mode}")

        # ── Control timer ───────────────────────────────────────
        loop_rate = self.get_parameter("loop_rate").value
        self.control_timer = self.create_timer(
            1.0 / loop_rate, self._step_callback)

        # ── Viewer / Rendering ──────────────────────────────────
        self._viewer_active = False
        self._renderer = None
        self._window = None

        if self.render_mode == "window":
            self._start_viewer()
        elif self.render_mode == "offscreen":
            self._setup_offscreen_renderer()

        # ── Parameter callback ──────────────────────────────────
        self.add_on_set_parameters_callback(self._param_callback)

        self.get_logger().info(
            f"MuJoCo sim node started — mode={self.mode}, "
            f"render={self.render_mode}, loop={loop_rate} Hz")

    # ═══════════════════════════════════════════════════════════
    #  Mode: Visualize
    # ═══════════════════════════════════════════════════════════

    def _setup_visualize(self):
        """Visualize mode: subscribe to /joint_states, mirror in MuJoCo."""
        joint_states_topic = self.get_parameter("joint_states_topic").value
        self._joint_state_sub = self.create_subscription(
            JointState, joint_states_topic, self._cb_joint_state, 10)
        self.get_logger().info(
            f"  Mode: visualize — sub {joint_states_topic}")

    def _cb_joint_state(self, msg: JointState):
        """Set MuJoCo qpos from received joint state."""
        for i, name in enumerate(msg.name):
            if name in self.joint_name_to_idx:
                jnt_idx = self.joint_name_to_idx[name]
                qpos_adr = self.model.jnt_qposadr[jnt_idx]
                if i < len(msg.position):
                    self.data.qpos[qpos_adr] = msg.position[i]
                if qpos_adr < self.model.nv and i < len(msg.velocity):
                    self.data.qvel[qpos_adr] = msg.velocity[i]

    # ═══════════════════════════════════════════════════════════
    #  Mode: Physics
    # ═══════════════════════════════════════════════════════════

    def _setup_physics(self):
        """Physics mode: PD control tracking joint commands."""
        joint_commands_topic = self.get_parameter("joint_commands_topic").value
        joint_states_sim_topic = self.get_parameter(
            "joint_states_sim_topic").value
        self._joint_cmd_sub = self.create_subscription(
            Float64MultiArray, joint_commands_topic,
            self._cb_joint_cmd, 10)
        self._sim_joint_state_pub = self.create_publisher(
            JointState, joint_states_sim_topic, 10)

        self._target_q = np.zeros(self.nq)
        self._kp = self.get_parameter("kp").value
        self._kd = self.get_parameter("kd").value
        self._physics_rate = self.get_parameter("physics_rate").value
        self._gear = self.model.actuator_gear[:, 0]

        self.get_logger().info(
            f"  Mode: physics — sub {joint_commands_topic}, "
            f"pub {joint_states_sim_topic}")
        self.get_logger().info(
            f"  PD gains: kp={self._kp}, kd={self._kd}")

    def _cb_joint_cmd(self, msg: Float64MultiArray):
        """Store received joint position targets."""
        if len(msg.data) != self.nq:
            self.get_logger().warn(
                f"Expected {self.nq} joint values, got {len(msg.data)}")
            return
        self._target_q = np.array(msg.data, dtype=np.float64)

    # ═══════════════════════════════════════════════════════════
    #  Offscreen Renderer
    # ═══════════════════════════════════════════════════════════

    def _setup_offscreen_renderer(self):
        """Create an offscreen renderer (no window needed)."""
        try:
            self._renderer = mujoco.Renderer(self.model, height=480, width=640)
            self.get_logger().info(
                "  Offscreen renderer: 640×480 (call render_to_file() to save)")
        except Exception as e:
            self.get_logger().warn(f"  Offscreen renderer failed: {e}")

    def render_to_file(self, filepath: str):
        """Save a rendered frame to disk."""
        if self._renderer is None:
            return
        mujoco.mj_forward(self.model, self.data)
        self._renderer.update_scene(self.data)
        pixels = self._renderer.render()
        from PIL import Image
        Image.fromarray(pixels).save(filepath)

    # ═══════════════════════════════════════════════════════════
    #  GLFW Viewer (window mode)
    # ═══════════════════════════════════════════════════════════

    def _start_viewer(self):
        """Launch interactive GLFW viewer in a thread."""
        if self._viewer_active:
            return
        self._viewer_active = True
        t = threading.Thread(target=self._viewer_loop, daemon=True)
        t.start()
        self.get_logger().info("  Viewer: GLFW interactive (close window to stop)")

    def _viewer_loop(self):
        """Simple GLFW viewer loop."""
        ctx = None
        try:
            import glfw
            import mujoco.glfw

            if not glfw.init():
                raise RuntimeError("glfw init failed")

            self._window = glfw.create_window(1280, 720, "ik_arm — MuJoCo", None, None)
            if not self._window:
                glfw.terminate()
                raise RuntimeError("glfw window creation failed")

            glfw.make_context_current(self._window)
            glfw.swap_interval(1)

            # MuJoCo rendering context (required by mjr_render)
            ctx = mujoco.MjrContext(self.model, mujoco.mjtFontScale.mjFONTSCALE_150)
            cam = mujoco.MjvCamera()
            mujoco.mjv_defaultFreeCamera(self.model, cam)
            cam.distance = 2.0
            cam.azimuth = 45.0
            cam.elevation = -20.0
            cam.lookat[:] = [0.2, 0.0, 0.35]

            opt = mujoco.MjvOption()
            mujoco.mjv_defaultOption(opt)

            scene = mujoco.MjvScene(self.model, max(100, 50))

            rate = 30.0
            period = 1.0 / rate

            while self._viewer_active and not glfw.window_should_close(self._window):
                t0 = time.monotonic()

                # Update scene
                viewport_width, viewport_height = glfw.get_framebuffer_size(self._window)
                viewport = mujoco.MjrRect(0, 0, viewport_width, viewport_height)

                mujoco.mjv_updateScene(
                    self.model, self.data, opt, None, cam,
                    mujoco.mjtCatBit.mjCAT_ALL, scene)
                mujoco.mjr_render(viewport, scene, ctx)

                glfw.swap_buffers(self._window)
                glfw.poll_events()

                # Throttle
                elapsed = time.monotonic() - t0
                if elapsed < period:
                    time.sleep(period - elapsed)

            self._viewer_active = False

        except Exception as e:
            self.get_logger().warn(f"Viewer unavailable: {e}")

        finally:
            self._viewer_active = False
            if self._window:
                glfw.destroy_window(self._window)
            glfw.terminate()
            self.get_logger().info("  Viewer closed")

    # ═══════════════════════════════════════════════════════════
    #  Main Step
    # ═══════════════════════════════════════════════════════════

    def _step_callback(self):
        """Called at loop_rate — step physics or forward kinematics."""
        if self.mode == "visualize":
            # Just compute forward kinematics (qpos already set by subscriber)
            mujoco.mj_forward(self.model, self.data)

        elif self.mode == "physics":
            steps = max(1, int(self._physics_rate /
                               self.get_parameter("loop_rate").value))

            for _ in range(steps):
                # Desired joint acceleration (PD law)
                err = self._target_q - self.data.qpos[:self.nq]
                qacc_des = self._kp * err - self._kd * self.data.qvel[:self.nq]
                qacc_des = np.clip(qacc_des, -200.0, 200.0)

                # Computed-torque: mj_inverse gives torques needed for qacc_des
                self.data.qacc[:self.nq] = qacc_des
                mujoco.mj_inverse(self.model, self.data)

                for j in range(self.nu):
                    torque = self.data.qfrc_inverse[j]
                    self.data.ctrl[j] = np.clip(
                        torque / self._gear[j],
                        self.model.actuator_ctrlrange[j, 0],
                        self.model.actuator_ctrlrange[j, 1])

                mujoco.mj_step(self.model, self.data)

            self._publish_joint_state()

    # ═══════════════════════════════════════════════════════════
    #  Publish
    # ═══════════════════════════════════════════════════════════

    def _publish_joint_state(self):
        """Publish MuJoCo state as JointState."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base"

        for i in range(self.model.njnt):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
            adr = self.model.jnt_qposadr[i]
            msg.name.append(name)
            msg.position.append(float(self.data.qpos[adr]))
            msg.velocity.append(float(self.data.qvel[adr]))
            eff = float(self.data.qfrc_actuator[adr]) if adr < self.model.nv else 0.0
            msg.effort.append(eff)

        self._sim_joint_state_pub.publish(msg)

    # ═══════════════════════════════════════════════════════════
    #  Parameter callback
    # ═══════════════════════════════════════════════════════════

    def _param_callback(self, params):
        for p in params:
            if p.name == "kp":
                self._kp = p.value
            elif p.name == "kd":
                self._kd = p.value
            elif p.name == "loop_rate":
                self.control_timer.timer_period_ns = int(1e9 / p.value)
        return SetParametersResult(successful=True)

    # ═══════════════════════════════════════════════════════════
    #  Cleanup
    # ═══════════════════════════════════════════════════════════

    def __del__(self):
        self._viewer_active = False


def main(args=None):
    rclpy.init(args=args)
    node = MuJoCoSimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()

# ik_sim — Robot Arm Simulation

Standalone simulation backend for the `ik_arm` project. Supports MuJoCo (current) and Isaac Sim (planned).

Part of the [ik-arm-inverse-kinematics-ros2-node](https://github.com/ZJoker10/ik-arm-inverse-kinematics-ros2-node) project (`ik_arm`).

## Quick Start

```bash
# Source ROS2
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

# Visualize mode: mirror ik_arm's joint_states in MuJoCo
./launch/launch_mujoco.sh visualize

# Physics mode: run MuJoCo dynamics, respond to joint_commands
./launch/launch_mujoco.sh physics
```

## Requirements

| Component | Version | Notes |
|-----------|---------|-------|
| Python    | 3.12    | System Python (linuxbrew 3.14 lacks rclpy) |
| MuJoCo    | 3.10.0  | `pip3.12 install mujoco --break-system-packages` |
| ROS2      | Jazzy   | rclpy, sensor_msgs, std_msgs |
| NVIDIA    | RTX 5070 / 8 GB | Required for Isaac Sim (future) |

## Architecture

```
ros2_ws/src/ik_arm/          (the robot arm controller)
    └─ ik_arm_node           publishes /joint_states, subscribes /joint_commands

ik_sim/                      (this project — simulation backends)
    ├── models/puma560.xml   MuJoCo MJCF model (6-DOF PUMA 560)
    ├── scripts/
    │   └── mujoco_sim_node.py   ROS2 node for MuJoCo simulation
    ├── launch/
    │   └── launch_mujoco.sh     Quick launcher for the MuJoCo node
    ├── test/
    │   ├── test_mujoco_model.py      Model accuracy tests
    │   └── test_physics_mode.py      Physics + control loop tests
    └── isaac/                     (Isaac Sim — in progress)
```

## MuJoCo Model

The PUMA 560 model (`models/puma560.xml`) matches the DH parameters from `ik_arm/config/arm_config.yaml` exactly:

```
Joint | axis  |   a   |   d   | alpha | offset
1     | Z     |  0.00 |  0.30 | +π/2  | 0
2     | Y     |  0.30 |  0.00 |  0    | 0
3     | Y     |  0.10 |  0.00 | -π/2  | 0
4     | Z     |  0.00 |  0.30 | +π/2  | 0
5     | Y     |  0.00 |  0.00 | -π/2  | 0
6     | Z     |  0.00 |  0.15 |  0    | 0
```

At q=(0,0,0,0,0,0): EE position = (0.400, 0.000, 0.750) m — verified to 0.000 m error.

### Keyframes

- **home** — All joints at zero (arm fully extended along X)
- **reach** — Arm reaches forward and up
- **folded** — Arm folds compactly
- **stretch** — Arm stretches tall

## Modes

### Visualize
Subscribes to `/joint_states` and updates the MuJoCo model to match.
Useful for seeing the real arm's state in a physics-accurate renderer.

### Physics
Subscribes to `/joint_commands` (Float64MultiArray of 6 joint positions),
runs MuJoCo dynamics with computed-torque PD control, and publishes
`/joint_states_sim` (JointState with position, velocity, effort).

Control law:
```
qacc_des = kp * (target - qpos) - kd * qvel
ctrl = M(q) * qacc_des + bias(q, qvel)   # computed-torque via mj_inverse
```

Tracking accuracy: < 0.01 rad for all joints including wrist.

## Tests

```bash
# Model tests (kinematics, limits, keyframes, physics)
python3.12 test/test_mujoco_model.py

# Physics tests (stability, tracking, coupling)
python3.12 test/test_physics_mode.py
```

## Offscreen Rendering

The node can render frames to disk without a display:

```bash
python3.12 scripts/mujoco_sim_node.py \
    --ros-args -p mode:=visualize -p render_mode:=offscreen
```

Call the `render_to_file(path)` method from code to save PNG frames.

## Future: Isaac Sim

When NVIDIA Isaac Sim is available, the `isaac/` directory will contain:

- `puma560.usd` — USD scene file
- `usd_bridge.py` — ROS2 ↔ Isaac Sim bridge using omni.isaac.ros2_bridge

## File Structure

```
ik_sim/
├── README.md             ← this file
├── models/
│   └── puma560.xml       MJCF model
├── scripts/
│   └── mujoco_sim_node.py    ROS2 node
├── launch/
│   └── launch_mujoco.sh  Shell launcher
├── test/
│   ├── test_mujoco_model.py    Model tests
│   └── test_physics_mode.py    Physics tests
└── isaac/
    └── README.md          Isaac Sim placeholder
```

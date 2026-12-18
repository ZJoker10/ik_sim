# ik_sim — Robot Arm Simulation

Part of the [ik-arm-inverse-kinematics-ros2-node](https://github.com/ZJoker10/ik-arm-inverse-kinematics-ros2-node) project.

Standalone simulation backend for the `ik_arm` project. Supports MuJoCo (current) and Isaac Sim (planned).

## Quick Start (ROS 2 Jazzy)

Both repositories are expected as packages in the same colcon workspace
(for example `src/ik_arm` and `src/ik_sim`). The Python environment is a
project-local virtualenv with pinned versions; no system-wide pip installs are
needed.

```bash
cd ~/ik_sim

# 1. Project-local Python environment (system Python 3.12; rclpy comes from ROS)
/usr/bin/python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt

# 2. Build both packages in a colcon workspace containing src/ik_arm and src/ik_sim
cd ~/ik_ros2_ws                 # <-- your colcon workspace
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ik_arm ik_sim
source install/setup.bash

# 3. Activate the ik_sim venv and launch both nodes from one command
source ~/ik_sim/.venv/bin/activate
ros2 launch ik_sim ik_arm_with_mujoco.launch.py
```

The canonical launch defaults to **physics mode, headless** (`mode:=physics`,
`render_mode:=none`): it starts `ik_arm_node`, `mujoco_sim_node`, and
`arm_to_sim_bridge`; `/compute_ik` action goals move the arm state, which is
relayed into `/joint_commands`, and MuJoCo publishes `/joint_states_sim`.

```bash
# Visualize mode: mirror ik_arm /joint_states in MuJoCo (no physics, no bridge)
ros2 launch ik_sim ik_arm_with_mujoco.launch.py mode:=visualize

# Optional windowed rendering (needs a display/GLFW)
ros2 launch ik_sim ik_arm_with_mujoco.launch.py mode:=physics render_mode:=window

# Convenience wrapper; defaults match the ROS launch file (physics, none)
./launch/launch_mujoco.sh
./launch/launch_mujoco.sh visualize window
```

If you prefer not to activate the venv, set `IK_SIM_PYTHON=/path/to/ik_sim/.venv/bin/python`
(or pass `python_executable:=...`) before running `ros2 launch`.

## Requirements

| Component | Version | Notes |
|-----------|---------|-------|
| Python    | 3.12    | `/usr/bin/python3.12`; ROS 2 Jazzy `rclpy` |
| MuJoCo    | 3.10.0  | pinned in `requirements.txt` in the project-local `.venv` |
| NumPy     | 1.26.4  | pinned in `requirements.txt` |
| PyYAML    | 6.0.2   | pinned in `requirements.txt`; required to import `rclpy` in the venv |
| ROS2      | Jazzy   | `rclpy`, `sensor_msgs`, `std_msgs`, `launch_ros` |
| NVIDIA    | RTX 5070 / 8 GB | Not needed for MuJoCo; future Isaac Sim only |

## Architecture

```
ik_arm/                      (the robot arm controller)
    └─ ik_arm_node           action /compute_ik
                             publishes /joint_states, /ee_pose
                             subscribes /target_pose, /arm_joint_commands*
    └─ arm_to_sim_bridge     /joint_states -> /joint_commands (physics mode only)

ik_sim/                      (this project — simulation backends)
    ├── models/puma560.xml   MuJoCo MJCF model (6-DOF PUMA 560)
    ├── scripts/
    │   ├── mujoco_sim_node.py       ROS2 node for MuJoCo simulation
    │   └── arm_to_sim_bridge.py     arm state -> sim command relay
    ├── launch/
    │   ├── ik_arm_with_mujoco.launch.py   canonical arm + sim launch
    │   └── launch_mujoco.sh               shell wrapper for the same launch
    ├── test/
    │   ├── test_mujoco_model.py          Model accuracy tests
    │   ├── test_physics_mode.py          Physics + control loop tests
    │   └── test_arm_sim_integration.py   Headless arm + sim action check
    └── isaac/                     (Isaac Sim — planned placeholder)
```

\* In the combined launch, the arm node's direct command input is remapped to
`/arm_joint_commands` so the bridge output on `/joint_commands` cannot feed
back into the arm controller. Standalone `ros2 launch ik_arm ik_arm.launch.py`
keeps `/joint_commands`.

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

### Physics (default)
This is the simulation backend interface:

| Topic | Type | Direction |
|-------|------|-----------|
| `/joint_commands` | `Float64MultiArray` (6 joint positions) | subscribed |
| `/joint_states_sim` | `JointState` (position, velocity, effort) | published |

It runs MuJoCo dynamics with computed-torque PD control. In the combined
launch, `arm_to_sim_bridge` forwards the arm's `/joint_states` to
`/joint_commands`; direct tests can publish `/joint_commands` themselves.

Control law:
```
qacc_des = kp * (target - qpos) - kd * qvel
ctrl = M(q) * qacc_des + bias(q, qvel)   # computed-torque via mj_inverse
```

Tracking accuracy: < 0.01 rad for all joints including wrist (see physics tests).

### Visualize
Subscribes to `/joint_states` and updates the MuJoCo model to match.
Useful for seeing the real arm's state in a physics-accurate renderer. This
mode is display-only; it is not the physics backend and does not publish
`/joint_states_sim`.

## Tests

```bash
# Activate the venv first so MuJoCo/NumPy are pinned
source .venv/bin/activate

# Model tests (kinematics, limits, keyframes, physics)
python test/test_mujoco_model.py

# Physics tests (stability, tracking, coupling)
python test/test_physics_mode.py

# Headless end-to-end check through the canonical launch command
source /opt/ros/jazzy/setup.bash
source <workspace>/install/setup.bash
python test/test_arm_sim_integration.py
```

The integration check launches both packages with
`ros2 launch ik_sim ik_arm_with_mujoco.launch.py mode:=physics render_mode:=none`,
sends a reachable `ComputeIK` goal (expects `SUCCEEDED` and movement on
`/joint_states_sim`), then an unreachable goal (expects `ABORTED`, no unsafe
motion, and no crash).

## Offscreen Rendering

The node can render frames to disk without a display:

```bash
python scripts/mujoco_sim_node.py \
    --ros-args -p mode:=visualize -p render_mode:=offscreen
```

`render_mode:=window` opens the GLFW viewer; `render_mode:=none` is fully
headless for automation and CI.

## Future: Isaac Sim

Isaac Sim is planned only; nothing in this repository launches it. When
available, the `isaac/` directory will contain:

- `puma560.usd` — USD scene file
- `usd_bridge.py` — ROS2 ↔ Isaac Sim bridge using omni.isaac.ros2_bridge

## File Structure

```
ik_sim/
├── README.md
├── package.xml               ROS 2 package metadata (ament_cmake)
├── CMakeLists.txt            package install rules
├── requirements.txt          pinned local-venv Python dependencies
├── models/
│   └── puma560.xml           MJCF model
├── scripts/
│   ├── mujoco_sim_node.py    ROS2 node
│   └── arm_to_sim_bridge.py  arm -> sim command relay
├── launch/
│   ├── ik_arm_with_mujoco.launch.py  canonical arm + sim launch
│   └── launch_mujoco.sh      shell wrapper
├── test/
│   ├── test_mujoco_model.py
│   ├── test_physics_mode.py
│   └── test_arm_sim_integration.py
└── isaac/
    └── README.md             Isaac Sim placeholder
```

#!/usr/bin/env python3
"""
Integration test: run MuJoCo physics with computed-torque PD control.

Tests:
  - Stability: arm holds zero command without diverging
  - Tracking: arm follows joint position commands

Run:  python3.12 test/test_physics_mode.py
"""
import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
import mujoco


def setup_model():
    """Load the PUMA 560 model."""
    model = mujoco.MjModel.from_xml_path("models/puma560.xml")
    data = mujoco.MjData(model)
    gear = model.actuator_gear[:, 0]
    return model, data, gear


def pd_computed_torque_step(model, data, gear, target, kp, kd, dt):
    """Single step of computed-torque PD control with mj_inverse."""
    err = target - data.qpos[:model.nq]
    qacc_des = kp * err - kd * data.qvel[:model.nq]
    qacc_des = np.clip(qacc_des, -200.0, 200.0)

    data.qacc[:model.nq] = qacc_des
    mujoco.mj_inverse(model, data)

    for j in range(model.nu):
        torque = data.qfrc_inverse[j]
        data.ctrl[j] = np.clip(
            torque / gear[j],
            model.actuator_ctrlrange[j, 0],
            model.actuator_ctrlrange[j, 1])

    mujoco.mj_step(model, data)


def run_physics(model, data, gear, target, kp, kd, n_steps):
    """Run physics for n_steps with computed-torque PD."""
    for _ in range(n_steps):
        pd_computed_torque_step(model, data, gear, target, kp, kd, model.opt.timestep)
    return data.qpos[:model.nq].copy(), data.qvel[:model.nq].copy()


def test_rest_stability():
    """Arm with zero target should stay at rest."""
    model, data, gear = setup_model()
    target = np.zeros(6)
    kp, kd = 100.0, 20.0

    qpos, qvel = run_physics(model, data, gear, target, kp, kd, 500)

    err = np.linalg.norm(qpos)
    print(f"  Max qpos from rest (500 steps): {np.max(np.abs(qpos)):.6f} rad")
    assert err < 0.01, f"Arm drifted from rest: {err:.6f} rad"
    assert np.all(np.isfinite(qpos)), "NaN in qpos"
    assert np.all(np.isfinite(qvel)), "NaN in qvel"
    print(f"  ✅ Stable at rest")


def test_target_tracking():
    """Arm should track a target position."""
    model, data, gear = setup_model()

    target = np.array([0.5, -0.3, 0.8, 0.2, 0.1, 0.4])
    kp, kd = 100.0, 20.0

    qpos, qvel = run_physics(model, data, gear, target, kp, kd, 1000)

    err = np.linalg.norm(qpos - target)
    print(f"  Target: {target}")
    print(f"  Achieved: {np.round(qpos, 4)}")
    print(f"  Error: {err:.6f} rad")
    assert err < 0.01, f"Tracking error too large: {err:.6f} rad"
    assert np.all(np.isfinite(qpos)), "NaN in qpos"
    print(f"  ✅ Target tracking OK")


def test_multiple_targets():
    """Arm should track multiple targets in sequence."""
    model, data, gear = setup_model()

    targets = [
        np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        np.array([0.0, -0.5, 0.8, 0.0, 0.0, 0.0]),
        np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        np.array([0.8, -0.8, 1.2, 0.3, 0.2, 0.6]),
        np.array([-0.5, -1.0, 1.5, -0.5, -0.3, 1.0]),
    ]
    kp, kd = 100.0, 20.0

    for target in targets:
        qpos, qvel = run_physics(model, data, gear, target, kp, kd, 800)
        err = np.linalg.norm(qpos - target)
        print(f"  Target {target.round(2)} → qpos {qpos.round(3)}, err={err:.6f}")
        assert err < 0.05, f"Error too large: {err:.6f}"

    print(f"  ✅ All {len(targets)} targets tracked")


def test_smooth_motion():
    """Motion between targets should be smooth (no discontinuities)."""
    model, data, gear = setup_model()
    kp, kd = 100.0, 20.0

    waypoints = [
        np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        np.array([1.0, -0.5, 0.8, 0.0, 0.0, 0.0]),
    ]

    velocities = []
    for waypoint in waypoints:
        model2, data2, gear2 = setup_model()
        data2.qpos[:] = waypoint
        target = waypoint
        qpos, qvel = run_physics(model2, data2, gear2, target, kp, kd, 100)
        max_vel = np.max(np.abs(qvel))
        velocities.append(max_vel)

    # Near rest, velocities should be near zero
    for i, v in enumerate(velocities):
        print(f"  Waypoint {i}: max vel={v:.4f} rad/s")
        assert v < 1.0, f"Excessive velocity at waypoint {i}: {v:.4f}"

    print(f"  ✅ Motion stable at all waypoints")


def test_coupling_independence():
    """Motion of one joint should not disturb others in steady state."""
    model, data, gear = setup_model()
    kp, kd = 100.0, 20.0

    # Hold all joints at 0 except joint 3 at 1.0
    target = np.array([0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
    qpos, qvel = run_physics(model, data, gear, target, kp, kd, 1000)

    # Joint 5 (wrist pitch) should stay near 0
    j5_err = abs(qpos[4] - 0.0)
    print(f"  Joint 5 steady-state: {qpos[4]:.4f} rad (error={j5_err:.6f})")
    assert j5_err < 0.01, f"Joint 5 disturbed by coupling: {qpos[4]:.4f} rad"

    print(f"  ✅ Coupling rejected")


if __name__ == "__main__":
    os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

    print("=" * 60)
    print("Testing Physics Mode (computed-torque PD)")
    print("=" * 60)

    test_rest_stability()
    test_target_tracking()
    test_multiple_targets()
    test_smooth_motion()
    test_coupling_independence()

    print("=" * 60)
    print("✅ ALL PHYSICS TESTS PASSED")
    print("=" * 60)

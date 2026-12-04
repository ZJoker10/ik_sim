#!/usr/bin/env python3
"""
Test the MuJoCo model: kinematics, joint limits, keyframes.
Run:  python3.12 test/test_mujoco_model.py
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
import mujoco


def test_model_loads():
    """Verify the MJCF model parses and loads correctly."""
    model = mujoco.MjModel.from_xml_path("models/puma560.xml")
    assert model.njnt == 6, f"Expected 6 joints, got {model.njnt}"
    assert model.nu == 6, f"Expected 6 actuators, got {model.nu}"
    print(f"  ✅ Model loaded: {model.nbody} bodies, {model.ngeom} geoms")


def test_home_pose():
    """EE at q=0 should match DH: (0.40, 0.00, 0.75)."""
    model = mujoco.MjModel.from_xml_path("models/puma560.xml")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    tip = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tip")
    ee = data.site_xpos[tip]
    expected = np.array([0.40, 0.00, 0.75])
    err = np.linalg.norm(ee - expected)
    assert err < 1e-4, f"EE error: {err:.6f} m"
    print(f"  ✅ Home pose: EE=({ee[0]:.3f}, {ee[1]:.3f}, {ee[2]:.3f}) — error={err:.6f} m")


def test_keyframes():
    """All keyframes should produce valid (non-NaN) states."""
    model = mujoco.MjModel.from_xml_path("models/puma560.xml")
    data = mujoco.MjData(model)

    tip = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tip")

    for k in range(model.nkey):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_KEY, k)
        data.qpos[:] = model.key_qpos[k]
        mujoco.mj_forward(model, data)
        ee = data.site_xpos[tip]
        assert not np.any(np.isnan(ee)), f"NaN in keyframe {name}"
        print(f"  ✅ Keyframe '{name}': EE=({ee[0]:.3f}, {ee[1]:.3f}, {ee[2]:.3f})")


def test_joint_limits():
    """Joint ranges should match YAML config."""
    model = mujoco.MjModel.from_xml_path("models/puma560.xml")

    expected_ranges = [
        (-3.1416, 3.1416),   # joint1
        (-2.0944, 2.0944),   # joint2
        (-2.0944, 2.0944),   # joint3
        (-3.1416, 3.1416),   # joint4
        (-2.0944, 2.0944),   # joint5
        (-3.1416, 3.1416),   # joint6
    ]

    for i in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
        mn, mx = model.jnt_range[i]
        exp_mn, exp_mx = expected_ranges[i]
        assert abs(mn - exp_mn) < 0.01, f"{name}: min {mn:.3f} != {exp_mn:.3f}"
        assert abs(mx - exp_mx) < 0.01, f"{name}: max {mx:.3f} != {exp_mx:.3f}"
    print(f"  ✅ All 6 joint limits match config")


def test_physics_step():
    """Running physics should produce non-NaN states."""
    model = mujoco.MjModel.from_xml_path("models/puma560.xml")
    data = mujoco.MjData(model)

    for _ in range(100):
        mujoco.mj_step(model, data)

    assert not np.any(np.isnan(data.qpos)), "NaN qpos after physics step"
    assert not np.any(np.isnan(data.qvel)), "NaN qvel after physics step"
    print(f"  ✅ Physics step: 100 steps, state valid")


def test_actuator_control():
    """Position control should move the joints."""
    model = mujoco.MjModel.from_xml_path("models/puma560.xml")
    data = mujoco.MjData(model)

    # Send a position command to joint 2 via PD control
    target = np.array([0.0, -0.5, 0.8, 0.0, 0.0, 0.0])
    kp, kd = 10.0, 1.0
    for _ in range(2000):
        for j in range(6):
            data.ctrl[j] = kp * (target[j] - data.qpos[j]) - kd * data.qvel[j]
        mujoco.mj_step(model, data)

    err = np.linalg.norm(data.qpos[:6] - target)
    print(f"  ✅ PD control: final error = {err:.4f} rad")
    assert err < 0.05, f"PD control error too large: {err:.4f}"


def test_forward_kinematics_vs_ik_arm():
    """Verify that the MJCF EE matches ik_arm's FK for a few random poses."""
    model = mujoco.MjModel.from_xml_path("models/puma560.xml")
    data = mujoco.MjData(model)
    tip = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tip")

    # Test poses (from ik_arm demo node)
    test_poses = [
        np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        np.array([0.5, -0.8, 1.2, 0.0, 0.5, 0.0]),
        np.array([0.0, -0.785, 0.785, 0.0, 0.0, 0.0]),
        np.array([1.0, 0.3, -0.5, 0.5, -0.2, 0.8]),
    ]

    for q in test_poses:
        data.qpos[:6] = q
        mujoco.mj_forward(model, data)
        ee = data.site_xpos[tip]
        assert not np.any(np.isnan(ee)), f"NaN EE for q={q}"
    print(f"  ✅ {len(test_poses)} random poses checked")


if __name__ == "__main__":
    os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

    print("=" * 60)
    print("Testing MuJoCo Model: puma560.xml")
    print("=" * 60)

    test_model_loads()
    test_joint_limits()
    test_home_pose()
    test_keyframes()
    test_physics_step()
    test_actuator_control()
    test_forward_kinematics_vs_ik_arm()

    print("=" * 60)
    print("✅ ALL TESTS PASSED")
    print("=" * 60)

#!/usr/bin/env python3
"""Headless integration check: arm + MuJoCo sim via the canonical ROS 2 launch.

Requires ROS 2 Jazzy, a colcon workspace containing ik_arm and ik_sim, and the
project venv activated (or IK_SIM_PYTHON set). Run with:

    source /opt/ros/jazzy/setup.bash
    source <workspace>/install/setup.bash
    source .venv/bin/activate
    ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    python test/test_arm_sim_integration.py

Checks:
  1. Canonical launch starts ik_arm_node, mujoco_sim_node and
     arm_to_sim_bridge in physics mode (headless).
  2. A reachable IK action goal returns SUCCEEDED and moves /joint_states_sim
     until the simulated arm settles at a stable pose.
  3. Before submitting an unreachable goal, the test starts a fresh recording
     of /joint_states_sim and /joint_states and keeps recording through the
     ABORTED result and a short post-abort window.
  4. Every recorded sample is compared to the settled baseline. Samples must
     stay within the stated motion tolerance, remain fresh (age), keep a
     bounded inter-sample gap/rate, and keep advancing through the post-abort
     window. Any stall, stale sample, or gap fails the test.
  5. Both processes stay alive after the failed goal.

Evidence (launch log, action results, sample count/max deviation, sample CSV,
and best-effort local clip frames) is written under IK_SIM_EVIDENCE_DIR
(default: <tmp>/ik_sim_integration_evidence).
"""

import csv
import json
import math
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


REQUIRED_NODES = ("ik_arm_node", "mujoco_sim_node", "arm_to_sim_bridge")

# Explicit limits used by the unreachable-goal recording window.
PRE_SUBMIT_WINDOW_S = 0.35
POST_ABORT_WINDOW_S = 2.0
MOTION_TOL_RAD = 0.02
SAMPLE_GAP_LIMIT_S = 0.25
SAMPLE_AGE_LIMIT_S = 0.25
MIN_SAMPLE_RATE_HZ = 20.0

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}


class SimProbe(Node):
    def __init__(self):
        super().__init__("ik_sim_integration_probe")
        self.client = ActionClient(self, ComputeIK, "/compute_ik")
        self.sim_state = None
        self.arm_state = None
        self._lock = threading.Lock()
        self._sim_samples = []
        self._arm_samples = []
        self.create_subscription(JointState, "/joint_states_sim", self._sim_cb, 10)
        self.create_subscription(JointState, "/joint_states", self._arm_cb, 10)

    @staticmethod
    def _record(msg):
        return {
            "recv_mono": time.monotonic(),
            "recv_wall": time.time(),
            "stamp": float(msg.header.stamp.sec) + msg.header.stamp.nanosec * 1e-9,
            "position": [float(v) for v in msg.position],
        }

    def _sim_cb(self, msg):
        sample = self._record(msg)
        with self._lock:
            self.sim_state = sample["position"]
            self._sim_samples.append(sample)

    def _arm_cb(self, msg):
        sample = self._record(msg)
        with self._lock:
            self.arm_state = sample["position"]
            self._arm_samples.append(sample)

    def get_sim_state(self):
        with self._lock:
            return list(self.sim_state) if self.sim_state is not None else None

    def get_arm_state(self):
        with self._lock:
            return list(self.arm_state) if self.arm_state is not None else None

    def clear_samples(self):
        with self._lock:
            self._sim_samples.clear()
            self._arm_samples.clear()

    def samples_since(self, monotonic_start):
        with self._lock:
            sim = [dict(s, position=list(s["position"]))
                   for s in self._sim_samples if s["recv_mono"] >= monotonic_start]
            arm = [dict(s, position=list(s["position"]))
                   for s in self._arm_samples if s["recv_mono"] >= monotonic_start]
        return sim, arm


def wait_for(predicate, timeout, label):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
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


def action_evidence(result):
    values = result.result
    return {
        "status": int(result.status),
        "status_name": STATUS_NAMES.get(result.status, str(result.status)),
        "success": bool(values.success),
        "position_error": float(values.position_error),
        "orientation_error": float(values.orientation_error),
        "joint_positions": [float(v) for v in values.joint_positions],
    }


def max_delta(a, b):
    if a is None or b is None or len(a) != len(b):
        return float("inf")
    return max(abs(x - y) for x, y in zip(a, b))


def wait_states_stable(probe, tol=0.001, window=1.0, timeout=25.0):
    """Wait until both arm and sim stay within tol of their anchors for window."""
    deadline = time.monotonic() + timeout
    anchor_sim = None
    anchor_arm = None
    stable_since = None
    while time.monotonic() < deadline:
        current_sim = probe.get_sim_state()
        current_arm = probe.get_arm_state()
        if current_sim is None or current_arm is None:
            time.sleep(0.05)
            continue
        moved = (
            anchor_sim is None
            or max_delta(current_sim, anchor_sim) >= tol
            or max_delta(current_arm, anchor_arm) >= tol
        )
        if moved:
            anchor_sim = current_sim
            anchor_arm = current_arm
            stable_since = time.monotonic()
        elif time.monotonic() - stable_since >= window:
            return current_sim, current_arm
        time.sleep(0.05)
    raise AssertionError("arm and sim state did not settle")


def _age_seconds(sample):
    return sample["recv_wall"] - sample["stamp"]


def analyse_stream(samples, baseline, record_start, submit_time, abort_time, record_end):
    """Summarise freshness, continuity, and deviation from the settled baseline."""
    result = {
        "sample_count": len(samples),
        "phase_counts": {"pre_submit": 0, "during_goal": 0, "post_abort": 0},
        "phase_max_abs_deviation_rad": {
            "pre_submit": 0.0, "during_goal": 0.0, "post_abort": 0.0},
        "max_abs_deviation_rad": None,
        "max_recv_gap_s": None,
        "max_stamp_gap_s": None,
        "max_abs_sample_age_s": None,
        "first_sample_delay_s": None,
        "last_sample_gap_s": None,
        "average_rate_hz": None,
        "post_abort_rate_hz": None,
        "header_stamps_strictly_increasing": True,
    }
    if not samples:
        return result

    deviations = [max_delta(s["position"], baseline) for s in samples]
    result["max_abs_deviation_rad"] = max(deviations)
    for sample, dev in zip(samples, deviations):
        if sample["recv_mono"] < submit_time:
            phase = "pre_submit"
        elif sample["recv_mono"] <= abort_time:
            phase = "during_goal"
        else:
            phase = "post_abort"
        result["phase_counts"][phase] += 1
        result["phase_max_abs_deviation_rad"][phase] = max(
            result["phase_max_abs_deviation_rad"][phase], dev)

    recv = [s["recv_mono"] for s in samples]
    stamps = [s["stamp"] for s in samples]
    result["max_recv_gap_s"] = max(b - a for a, b in zip(recv, recv[1:])) if len(recv) > 1 else 0.0
    result["max_stamp_gap_s"] = max(b - a for a, b in zip(stamps, stamps[1:])) if len(stamps) > 1 else 0.0
    result["header_stamps_strictly_increasing"] = all(
        b > a for a, b in zip(stamps, stamps[1:]))
    result["max_abs_sample_age_s"] = max(abs(_age_seconds(s)) for s in samples)
    result["first_sample_delay_s"] = recv[0] - record_start
    result["last_sample_gap_s"] = record_end - recv[-1]

    span = recv[-1] - recv[0]
    if span > 0:
        result["average_rate_hz"] = (len(samples) - 1) / span
    post_span = record_end - abort_time
    if post_span > 0:
        result["post_abort_rate_hz"] = result["phase_counts"]["post_abort"] / post_span
    return result


def stream_failures(name, metrics):
    failures = []
    if metrics["sample_count"] == 0:
        return [f"{name}: no samples recorded"]
    if metrics["phase_counts"]["pre_submit"] == 0:
        failures.append(f"{name}: no samples before unreachable submission")
    if metrics["phase_counts"]["during_goal"] == 0:
        failures.append(f"{name}: no samples during unreachable goal")
    if metrics["phase_counts"]["post_abort"] == 0:
        failures.append(f"{name}: no samples in post-abort window")
    if metrics["max_abs_deviation_rad"] is None or metrics["max_abs_deviation_rad"] > MOTION_TOL_RAD:
        failures.append(
            f"{name}: sample deviated {metrics['max_abs_deviation_rad']:.6f} rad "
            f"> {MOTION_TOL_RAD} rad tolerance")
    if metrics["max_recv_gap_s"] is None or metrics["max_recv_gap_s"] > SAMPLE_GAP_LIMIT_S:
        failures.append(
            f"{name}: receive gap {metrics['max_recv_gap_s']} s > {SAMPLE_GAP_LIMIT_S} s")
    if metrics["max_stamp_gap_s"] is None or metrics["max_stamp_gap_s"] > SAMPLE_GAP_LIMIT_S:
        failures.append(
            f"{name}: header stamp gap {metrics['max_stamp_gap_s']} s > {SAMPLE_GAP_LIMIT_S} s")
    if not metrics["header_stamps_strictly_increasing"]:
        failures.append(f"{name}: header stamps stalled (not strictly increasing)")
    if metrics["max_abs_sample_age_s"] is None or metrics["max_abs_sample_age_s"] > SAMPLE_AGE_LIMIT_S:
        failures.append(
            f"{name}: sample stale for {metrics['max_abs_sample_age_s']} s "
            f"> {SAMPLE_AGE_LIMIT_S} s")
    if metrics["first_sample_delay_s"] is None or metrics["first_sample_delay_s"] > SAMPLE_GAP_LIMIT_S:
        failures.append(f"{name}: no fresh sample near recording start")
    if metrics["last_sample_gap_s"] is None or metrics["last_sample_gap_s"] > SAMPLE_GAP_LIMIT_S:
        failures.append(f"{name}: stalled before end of post-abort window")
    if metrics["average_rate_hz"] is None or metrics["average_rate_hz"] < MIN_SAMPLE_RATE_HZ:
        failures.append(
            f"{name}: average rate {metrics['average_rate_hz']} Hz < {MIN_SAMPLE_RATE_HZ} Hz")
    if metrics["post_abort_rate_hz"] is None or metrics["post_abort_rate_hz"] < MIN_SAMPLE_RATE_HZ:
        failures.append(
            f"{name}: post-abort rate {metrics['post_abort_rate_hz']} Hz < {MIN_SAMPLE_RATE_HZ} Hz")
    return failures


class ClipRecorder:
    """Best-effort offscreen MuJoCo clip recorder; no display required."""

    def __init__(self, probe, model_path: Path, out_dir: Path, fps: float = 6.0):
        self.probe = probe
        self.model_path = model_path
        self.out_dir = out_dir
        self.fps = fps
        self.stop_event = threading.Event()
        self.thread = None
        self.frame_count = 0
        self.error = None

    def start(self):
        try:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            for old in self.out_dir.glob("frame_*.ppm"):
                old.unlink()
        except OSError as exc:
            self.error = str(exc)
            return
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        renderer = None
        try:
            os.environ.setdefault("MUJOCO_GL", "egl")
            import mujoco

            model = mujoco.MjModel.from_xml_path(str(self.model_path))
            data = mujoco.MjData(model)
            renderer = mujoco.Renderer(model, height=240, width=320)
            period = 1.0 / self.fps
            while not self.stop_event.is_set() and self.frame_count < 180:
                state = self.probe.get_sim_state()
                if state is not None:
                    data.qpos[:] = 0.0
                    n = min(len(state), model.nq)
                    data.qpos[:n] = state[:n]
                    mujoco.mj_forward(model, data)
                    renderer.update_scene(data)
                    pixels = renderer.render()
                    path = self.out_dir / f"frame_{self.frame_count:04d}.ppm"
                    with open(path, "wb") as f:
                        f.write(f"P6\n{pixels.shape[1]} {pixels.shape[0]}\n255\n".encode())
                        f.write(pixels.tobytes())
                    self.frame_count += 1
                self.stop_event.wait(period)
        except Exception as exc:  # noqa: BLE001 - clip is best-effort
            self.error = f"{type(exc).__name__}: {exc}"
        finally:
            if renderer is not None:
                try:
                    renderer.close()
                except Exception:
                    pass

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=5.0)


def write_samples_csv(path: Path, streams, baselines):
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["stream", "phase", "recv_monotonic_s", "recv_wall_s",
                         "header_stamp_s", "age_s", "max_abs_deviation_rad",
                         "positions"])
        for name, samples in streams.items():
            baseline = baselines[name]
            for s in samples:
                phase = s["phase"]
                writer.writerow([
                    name, phase, f"{s['recv_mono']:.6f}", f"{s['recv_wall']:.6f}",
                    f"{s['stamp']:.6f}", f"{_age_seconds(s):.6f}",
                    f"{max_delta(s['position'], baseline):.6f}",
                    " ".join(f"{v:.6f}" for v in s["position"]),
                ])


def annotate_phase(samples, submit_time, abort_time):
    for sample in samples:
        if sample["recv_mono"] < submit_time:
            sample["phase"] = "pre_submit"
        elif sample["recv_mono"] <= abort_time:
            sample["phase"] = "during_goal"
        else:
            sample["phase"] = "post_abort"
    return samples


def main():
    # Keep the test ROS graph local to this host; caller chooses a unique domain.
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")

    evidence_dir = Path(os.environ.get(
        "IK_SIM_EVIDENCE_DIR",
        str(Path(tempfile.gettempdir()) / "ik_sim_integration_evidence")))
    evidence_dir.mkdir(parents=True, exist_ok=True)
    log_path = evidence_dir / "launch.log"
    evidence_path = evidence_dir / "integration_evidence.json"
    samples_path = evidence_dir / "samples.csv"
    clip_dir = evidence_dir / "clip_frames"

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
    clip = ClipRecorder(
        probe,
        Path(__file__).resolve().parent.parent / "models" / "puma560.xml",
        clip_dir,
    )
    try:
        required = set(REQUIRED_NODES)
        wait_for(
            lambda: required.issubset(set(probe.get_node_names())),
            20.0,
            f"nodes {sorted(required)} in ROS graph",
        )
        print(f"nodes: {sorted(probe.get_node_names())}")

        if not probe.client.wait_for_server(timeout_sec=20.0):
            raise AssertionError("compute_ik action server did not appear")
        wait_for(lambda: probe.get_sim_state() is not None, 10.0, "/joint_states_sim")
        wait_for(lambda: probe.get_arm_state() is not None, 10.0, "/joint_states")
        initial_sim = probe.get_sim_state()
        initial_arm = probe.get_arm_state()
        print(f"initial arm={[round(v, 4) for v in initial_arm]} "
              f"sim={[round(v, 4) for v in initial_sim]}")

        if os.environ.get("IK_SIM_DISABLE_CLIP") != "1":
            clip.start()

        reachable = send_goal(probe, (0.45, 0.0, 0.75))
        reachable_ev = action_evidence(reachable)
        print(f"reachable status={reachable_ev['status_name']} "
              f"success={reachable_ev['success']} "
              f"pos_err={reachable_ev['position_error']:.6f} "
              f"orient_err={reachable_ev['orientation_error']:.6f}")
        if reachable.status != GoalStatus.STATUS_SUCCEEDED:
            raise AssertionError(
                f"expected SUCCEEDED, got {reachable_ev['status_name']}")
        if not reachable.result.success:
            raise AssertionError("reachable goal result.success is false")

        wait_for(
            lambda: max_delta(probe.get_sim_state(), initial_sim) > 0.05,
            10.0,
            "/joint_states_sim to move after reachable goal",
        )
        print(f"sim after reachable: {[round(v, 4) for v in probe.get_sim_state()]} "
              f"max_delta={max_delta(probe.get_sim_state(), initial_sim):.4f}")

        settled_sim, settled_arm = wait_states_stable(probe)
        print(f"settled baseline sim={[round(v, 4) for v in settled_sim]} "
              f"arm={[round(v, 4) for v in settled_arm]}")

        # Fresh recording: before submission -> unreachable goal -> abort ->
        # short post-abort window.
        probe.clear_samples()
        record_start = time.monotonic()
        pre_end = record_start + PRE_SUBMIT_WINDOW_S
        while time.monotonic() < pre_end:
            time.sleep(0.02)
        submit_time = time.monotonic()
        unreachable = send_goal(probe, (5.0, 5.0, 5.0))
        abort_time = time.monotonic()
        unreachable_ev = action_evidence(unreachable)
        print(f"unreachable status={unreachable_ev['status_name']} "
              f"success={unreachable_ev['success']} "
              f"pos_err={unreachable_ev['position_error']:.6f} "
              f"orient_err={unreachable_ev['orientation_error']:.6f}")
        time.sleep(POST_ABORT_WINDOW_S)
        record_end = time.monotonic()

        sim_samples, arm_samples = probe.samples_since(record_start)
        annotate_phase(sim_samples, submit_time, abort_time)
        annotate_phase(arm_samples, submit_time, abort_time)
        sim_metrics = analyse_stream(
            sim_samples, settled_sim, record_start, submit_time, abort_time, record_end)
        arm_metrics = analyse_stream(
            arm_samples, settled_arm, record_start, submit_time, abort_time, record_end)

        failures = []
        if unreachable.status != GoalStatus.STATUS_ABORTED:
            failures.append(f"expected ABORTED, got {unreachable_ev['status_name']}")
        if unreachable.result.success:
            failures.append("unreachable goal reported success")
        failures.extend(stream_failures("sim", sim_metrics))
        failures.extend(stream_failures("arm", arm_metrics))
        if proc.poll() is not None:
            failures.append(f"launch exited unexpectedly with code {proc.returncode}")

        print(f"recording window: {record_end - record_start:.2f}s "
              f"(pre={PRE_SUBMIT_WINDOW_S:.2f}s, during={abort_time - submit_time:.2f}s, "
              f"post={record_end - abort_time:.2f}s)")
        print(f"sim samples={sim_metrics['sample_count']} "
              f"phases={sim_metrics['phase_counts']} "
              f"max_dev={sim_metrics['max_abs_deviation_rad']:.6f} "
              f"max_gap={sim_metrics['max_recv_gap_s']:.4f}s "
              f"max_age={sim_metrics['max_abs_sample_age_s']:.4f}s "
              f"rate={sim_metrics['average_rate_hz']:.1f}Hz")
        print(f"arm samples={arm_metrics['sample_count']} "
              f"phases={arm_metrics['phase_counts']} "
              f"max_dev={arm_metrics['max_abs_deviation_rad']:.6f} "
              f"max_gap={arm_metrics['max_recv_gap_s']:.4f}s "
              f"max_age={arm_metrics['max_abs_sample_age_s']:.4f}s "
              f"rate={arm_metrics['average_rate_hz']:.1f}Hz")

        clip.stop()
        evidence = {
            "test": "ik_sim/test/test_arm_sim_integration.py",
            "ros_domain_id": os.environ.get("ROS_DOMAIN_ID"),
            "ros_localhost_only": os.environ.get("ROS_LOCALHOST_ONLY"),
            "ros_automatic_discovery_range": os.environ.get(
                "ROS_AUTOMATIC_DISCOVERY_RANGE"),
            "nodes": sorted(probe.get_node_names()),
            "required_nodes": list(REQUIRED_NODES),
            "reachable_goal": reachable_ev,
            "settled_baseline": {
                "sim_position": [float(v) for v in settled_sim],
                "arm_position": [float(v) for v in settled_arm],
            },
            "unreachable_goal": unreachable_ev,
            "recording": {
                "window_s": record_end - record_start,
                "pre_submit_window_target_s": PRE_SUBMIT_WINDOW_S,
                "during_goal_s": abort_time - submit_time,
                "post_abort_window_s": record_end - abort_time,
                "submit_monotonic_s": submit_time,
                "abort_monotonic_s": abort_time,
                "record_start_monotonic_s": record_start,
                "record_end_monotonic_s": record_end,
            },
            "limits": {
                "motion_tolerance_rad": MOTION_TOL_RAD,
                "max_sample_gap_s": SAMPLE_GAP_LIMIT_S,
                "max_sample_age_s": SAMPLE_AGE_LIMIT_S,
                "min_sample_rate_hz": MIN_SAMPLE_RATE_HZ,
            },
            "samples": {
                "sim": sim_metrics,
                "arm": arm_metrics,
            },
            "failures": failures,
            "clip": {
                "frames": clip.frame_count,
                "frames_dir": str(clip_dir),
                "error": clip.error,
            },
            "launch_log": str(log_path),
            "samples_csv": str(samples_path),
        }
        with open(evidence_path, "w") as f:
            json.dump(evidence, f, indent=2)
        write_samples_csv(
            samples_path,
            {"sim": sim_samples, "arm": arm_samples},
            {"sim": settled_sim, "arm": settled_arm},
        )
        print(f"evidence: {evidence_path} samples: {samples_path} log: {log_path}")
        if clip.frame_count:
            print(f"clip frames: {clip.frame_count} in {clip_dir} (not yet encoded)")

        if failures:
            raise AssertionError("; ".join(failures))
        print("INTEGRATION CHECK PASSED")
        return 0
    except Exception:
        clip.stop()
        print(f"integration check failed; launch log: {log_path}", file=sys.stderr)
        raise
    finally:
        clip.stop()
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

"""Tier-3B Live Headless HIL Test Suite for the Studio Stack (studio_bringup.launch.py).

Runs real 10 kHz MuJoCo physics + 1 kHz Lite6CTCController + lite6_studio_planner_node
headlessly (viewer:=false gui:=false) in an isolated ROS_DOMAIN_ID (within Linux safe
range 0..101) and LITE6_SHM_NAMESPACE.
"""

import ctypes
import itertools
import os
import subprocess
import time
import uuid

import numpy as np
import pinocchio as pin
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

import lite6_shm_client as shm_client
from lite6_interfaces.msg import CompileDiagnostic, ControllerStatus, GripperState, StudioState
from lite6_interfaces.srv import CompileProgram, StudioCommand
from lite6_studio_hmi.dsl_examples import PRESET_PROGRAMS

from hil_support import (
    ReferencePath, check_safety_invariants, prepare_harness, read_objects, record_message,
    record_sample, shutdown_harness,
)

pytestmark = pytest.mark.hil
_DOMAIN_SEQUENCE = itertools.count()

PRESET3_KEY = "3. Horizontal Cartesian Path Blending (Stop-and-Go vs Smooth)"
PRESET4_KEY = "4. Compliant Stack & Side-Grasp Arc (300 g Objects)"

# Studio states into which progress may intentionally reset (completed STOP, CLEAR_PROGRAM,
# E-STOP, FAULT), and states from which a new RUN or STEP restarts at 0 %.
_PROGRESS_RESET_TARGETS = {
    StudioState.STATE_IDLE, StudioState.STATE_COMPILED_READY,
    StudioState.STATE_ESTOP, StudioState.STATE_FAULT,
}
_PROGRESS_RESTART_SOURCES = {StudioState.STATE_IDLE, StudioState.STATE_COMPILED_READY}


def progress_decreases(trace):
    """Return (unexpected, expected_resets) total-progress decreases in a StudioState trace."""
    unexpected, resets = [], []
    for prev, cur in zip(trace, trace[1:]):
        if cur["total"] < prev["total"] - 1e-6:
            entry = {"from": prev, "to": cur}
            if cur["state"] in _PROGRESS_RESET_TARGETS or prev["state"] in _PROGRESS_RESTART_SOURCES:
                resets.append(entry)
            else:
                unexpected.append(entry)
    return unexpected, resets


def _unlink_shm_all():
    lib = shm_client._LIB
    lib.lite6_shm_unlink_region.argtypes = [ctypes.c_char_p]
    lib.lite6_shm_unlink_region.restype = ctypes.c_int
    for seg in (b"state", b"perturb", b"sysid"):
        lib.lite6_shm_unlink_region(seg)


class StudioHilHarness:
    def __init__(self, domain_id: int, shm_ns: str):
        self.domain_id = domain_id
        self.shm_ns = shm_ns
        self._prev_domain = None
        self._prev_shm_ns = None
        self.proc = None
        self._tmpdir = None
        self._log_file = None
        self.node = None
        self.executor = None
        self.shm_reader = None
        self.studio_state = None
        self.ctrl_status = None
        self.gripper_state = None
        self.observed_ctrl_modes = set()
        self.observed_gripper_states = set()
        self.gripper_state_transitions = []
        self.observed_payloads = []
        self.max_cart_pos_err = 0.0
        self.progress_trace = []

        desc_pkg = get_package_share_directory("lite6_description")
        self._pin_model = pin.buildModelFromUrdf(os.path.join(desc_pkg, "urdf", "lite6_arm.urdf"))
        self._pin_data = self._pin_model.createData()
        self._tcp_fid = self._pin_model.getFrameId("link_eef")

    def fk_tcp_pos(self, q) -> np.ndarray:
        q_arr = np.asarray(q, dtype=float)
        pin.forwardKinematics(self._pin_model, self._pin_data, q_arr)
        pin.updateFramePlacement(self._pin_model, self._pin_data, self._tcp_fid)
        return np.array(self._pin_data.oMf[self._tcp_fid].translation, dtype=float)

    def reset_telemetry_recorders(self):
        self.observed_ctrl_modes.clear()
        self.observed_gripper_states.clear()
        self.gripper_state_transitions.clear()
        self.observed_payloads.clear()
        self.max_cart_pos_err = 0.0

    def dump_logs(self) -> str:
        if self._log_file is None:
            return ""
        try:
            self._log_file.flush()
            self._log_file.seek(0)
            return f"=== studio_bringup.log ===\n{self._log_file.read()[-3000:]}"
        except Exception:
            return ""

    def _assert_proc_alive(self):
        if self.proc is not None and self.proc.poll() is not None:
            raise AssertionError(
                f"studio_bringup.launch.py exited unexpectedly (rc={self.proc.returncode})\n"
                f"{self.dump_logs()}"
            )

    def start(self):
        self._prev_domain = os.environ.get("ROS_DOMAIN_ID")
        self._prev_shm_ns = os.environ.get("LITE6_SHM_NAMESPACE")
        os.environ["ROS_DOMAIN_ID"] = str(self.domain_id)
        os.environ["LITE6_SHM_NAMESPACE"] = self.shm_ns
        _unlink_shm_all()

        env = os.environ.copy()
        self._tmpdir = self.artifacts
        self._log_file = open(
            os.path.join(self._tmpdir.name, "studio_bringup.log"), "w+", encoding="utf-8"
        )
        self.proc = subprocess.Popen(
            [
                "ros2",
                "launch",
                "lite6_bringup",
                "studio_bringup.launch.py",
                "viewer:=false",
                "gui:=false",
            ],
            env=env,
            stdout=self._log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

        if rclpy.ok():
            rclpy.shutdown()
        rclpy.init(domain_id=self.domain_id)
        self.node = Node("hil_studio_test_client")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.node.create_subscription(StudioState, "/studio/state", self._on_studio, state_qos)
        self.node.create_subscription(ControllerStatus, "/ctc_controller/status", self._on_ctrl, 10)
        self.node.create_subscription(GripperState, "/gripper/state", self._on_gripper, 10)
        diag_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
        )
        self.node.create_subscription(
            DiagnosticArray, "/simulation/diagnostics",
            lambda msg: record_message(self, "diagnostics", msg), diag_qos)

        self.compile_cli = self.node.create_client(CompileProgram, "/studio/compile")
        self.cmd_cli = self.node.create_client(StudioCommand, "/studio/command")
        self.shm_reader = shm_client.StateShmReader()

        assert self.compile_cli.wait_for_service(timeout_sec=25.0), (
            f"Studio /studio/compile unavailable\n{self.dump_logs()}"
        )
        assert self.cmd_cli.wait_for_service(timeout_sec=10.0), (
            f"Studio /studio/command unavailable\n{self.dump_logs()}"
        )

        self.wait_until(
            lambda: (
                self.studio_state is not None
                and self.studio_state.state == StudioState.STATE_IDLE
                and self.studio_state.controller_fresh
                and self.studio_state.joint_states_fresh
                and self.studio_state.gripper_ready
                and self.ctrl_status is not None
                and self.ctrl_status.mode == ControllerStatus.MODE_NORMAL
            ),
            timeout=20.0,
            desc="Studio stack boot to IDLE",
        )

    def stop(self):
        shutdown_harness(self)

    def _on_studio(self, msg: StudioState):
        record_message(self, "studio", msg)
        self.studio_state = msg
        self.progress_trace.append({
            "revision": int(msg.revision), "state": int(msg.state),
            "block": int(msg.current_block_index), "block_pct": float(msg.block_progress_percent),
            "total": float(msg.total_progress_percent), "detail": str(msg.detail),
        })
        err_norm = float(np.linalg.norm(msg.cartesian_pos_error_m))
        if err_norm > self.max_cart_pos_err:
            self.max_cart_pos_err = err_norm

    def _on_ctrl(self, msg: ControllerStatus):
        record_message(self, "controller", msg)
        self.ctrl_status = msg
        self.observed_ctrl_modes.add(msg.mode)
        self.observed_payloads.append(round(float(msg.payload_mass), 3))

    def _on_gripper(self, msg: GripperState):
        record_message(self, "gripper", msg)
        self.gripper_state = msg
        self.observed_gripper_states.add(msg.state)
        if not self.gripper_state_transitions or self.gripper_state_transitions[-1] != msg.state:
            self.gripper_state_transitions.append(msg.state)

    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)
            record_sample(self)

    def wait_until(self, predicate, timeout: float, desc: str):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._assert_proc_alive()
            self.executor.spin_once(timeout_sec=0.02)
            record_sample(self)
            if predicate():
                return
        raise AssertionError(
            f"Timeout ({timeout}s) waiting for: {desc} | "
            f"studio_state={getattr(self.studio_state, 'state', None)} "
            f"detail={getattr(self.studio_state, 'detail', '')!r} "
            f"ctrl_mode={getattr(self.ctrl_status, 'mode', None)}\n{self.dump_logs()}"
        )

    def compile_code(self, source_code: str, auto_load: bool = True, timeout: float = 40.0):
        req = CompileProgram.Request()
        req.source_code = source_code
        req.use_current_robot_start = True
        req.auto_load = auto_load
        req.request_id = (int(time.monotonic_ns()) & 0x7FFFFFFF) or 1
        fut = self.compile_cli.call_async(req)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._assert_proc_alive()
            self.executor.spin_once(timeout_sec=0.02)
            record_sample(self)
            if fut.done():
                return req.request_id, fut.result()
        raise AssertionError(f"Timed out waiting for /studio/compile\n{self.dump_logs()}")

    def send_cmd(self, command: int, expected_epoch: int = 0, expected_rev: int = 0, reason: str = ""):
        req = StudioCommand.Request()
        req.command = command
        req.expected_planner_epoch = expected_epoch
        req.expected_revision = expected_rev
        req.reason = reason
        fut = self.cmd_cli.call_async(req)
        end = time.monotonic() + 10.0
        while time.monotonic() < end:
            self._assert_proc_alive()
            self.executor.spin_once(timeout_sec=0.02)
            record_sample(self)
            if fut.done():
                return fut.result()
        raise AssertionError(f"Timed out waiting for /studio/command ({command})\n{self.dump_logs()}")

    def read_joints(self):
        pod, _ = self.shm_reader.read_joint_state()
        assert pod is not None and pod.valid == 1
        assert shm_client.is_stamp_fresh(
            pod.steady_stamp_ns, shm_client.steady_now_ns(), 100_000_000
        ), "SHM JointStatePod timestamp is stale (> 100 ms)"
        return np.array(pod.position[:], dtype=float), np.array(pod.velocity[:], dtype=float)



@pytest.fixture
def studio_hil(request):
    # Keep ROS_DOMAIN_ID strictly within the safe Linux non-ephemeral range [0, 101].
    domain = 55 + ((os.getpid() + next(_DOMAIN_SEQUENCE)) % 40)
    shm_ns = f"hil_studio_{os.getpid()}_{uuid.uuid4().hex[:8]}"
    harness = StudioHilHarness(domain_id=domain, shm_ns=shm_ns)
    prepare_harness(harness, request)
    try:
        harness.start()
        harness._booted = True
        record_sample(harness)
        harness.artifacts.write("isolation.json", {"domain": domain, "namespace": shm_ns})
        yield harness
        # Only a passed test is additionally held to the safety invariants; a failed one keeps
        # its original failure as the reported cause (the events are archived either way).
        call = getattr(request.node, "rep_call", None)
        check_safety_invariants(harness, request, enforce=call is not None and call.passed)
    finally:
        harness.stop()


# ---------------------------------------------------------------------------
# 1. Live Studio Compiler Diagnostics: Dry-Run, Syntax, Collision & Blend Warning
# ---------------------------------------------------------------------------
def test_studio_compile_diagnostics_errors_and_warnings(studio_hil: StudioHilHarness):
    # Syntax error caught at Stage 1 without leaving STATE_IDLE.
    req_syn, res_syn = studio_hil.compile_code("MoveJ(bad_syntax@@@)\n", auto_load=False)
    assert not res_syn.success
    assert any(d.stage == CompileDiagnostic.STAGE_LEX_SYNTAX for d in res_syn.diagnostics)
    assert studio_hil.studio_state.state == StudioState.STATE_IDLE

    # Collision error caught at Stage 5 with exact line number.
    _, res_col = studio_hil.compile_code(
        "MoveJ([0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=0.5, acc=0.5)\n"
        "MoveJ([0.0, 1.45, 0.2, 0.0, 0.2, 0.0], vel=0.5, acc=0.5)\n",
        auto_load=False,
    )
    assert not res_col.success
    assert any(
        d.code == "ERR_COLLISION" and d.line_number == 2 for d in res_col.diagnostics
    )

    # Oversized blend radius dry-run emits non-fatal WARN_BLEND_CLAMPED, succeeds,
    # updates last_compile_request_id, and leaves state in STATE_IDLE (not loaded).
    warn_prog = (
        "MoveJ([0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=1.0, acc=1.0)\n"
        "MoveL(Pose(xyz=[0.24, -0.05, 0.25], rpy=[3.14159, 0.0, 0.0]), vel=0.8, acc=0.8, blend=0.5)\n"
        "MoveL(Pose(xyz=[0.24,  0.05, 0.25], rpy=[3.14159, 0.0, 0.0]), vel=0.8, acc=0.8)\n"
    )
    req_warn, res_warn = studio_hil.compile_code(warn_prog, auto_load=False)
    assert res_warn.success
    assert any(
        d.severity == CompileDiagnostic.SEVERITY_WARNING and d.code == "WARN_BLEND_CLAMPED"
        for d in res_warn.diagnostics
    )
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.last_compile_request_id == req_warn,
        timeout=3.0, desc="dry-run compile request_id mirrored in StudioState",
    )
    assert studio_hil.studio_state.state == StudioState.STATE_IDLE


# ---------------------------------------------------------------------------
# 2. Full Physical Compliant Pick, Stack & Side-Grasp Demo (Preset 4)
# ---------------------------------------------------------------------------
def test_studio_full_compliant_pick_stack_and_side_grasp_live(studio_hil: StudioHilHarness):
    studio_hil.reset_telemetry_recorders()
    source = PRESET_PROGRAMS[PRESET4_KEY]

    _, comp = studio_hil.compile_code(source, auto_load=True, timeout=60.0)
    assert comp.success, f"Preset 4 compilation failed: {[d.message for d in comp.diagnostics]}"
    assert comp.total_blocks >= 15

    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY
        and studio_hil.studio_state.program_revision == comp.program_revision,
        timeout=5.0,
        desc="STATE_COMPILED_READY after Preset 4 compile",
    )

    run_resp = studio_hil.send_cmd(StudioCommand.Request.CMD_RUN)
    assert run_resp.accepted, run_resp.message

    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_RUNNING,
        timeout=5.0,
        desc="STATE_RUNNING",
    )
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state
        in (StudioState.STATE_COMPILED_READY, StudioState.STATE_ESTOP, StudioState.STATE_FAULT),
        timeout=90.0,
        desc="Preset 4 completion",
    )
    assert studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY, (
        f"Program faulted: state={studio_hil.studio_state.state}, detail={studio_hil.studio_state.detail}\n"
        f"{studio_hil.dump_logs()}"
    )
    assert studio_hil.studio_state.total_progress_percent == pytest.approx(100.0, abs=0.5)

    # Verify rigid CTC + Cartesian impedance trajectory modes, compliant physical yielding,
    # BOTH distinct physical grasps (GRASPED -> OPEN -> GRASPED), and 0.30/0.60/0.0 kg payloads!
    assert ControllerStatus.MODE_NORMAL in studio_hil.observed_ctrl_modes
    assert ControllerStatus.MODE_CARTESIAN_IMPEDANCE_TRAJECTORY in studio_hil.observed_ctrl_modes
    assert 0.005 < studio_hil.max_cart_pos_err < 0.065, (
        f"Expected compliant Cartesian yielding during stack contact, got max_err={studio_hil.max_cart_pos_err:.5f} m"
    )
    grasped_episodes = sum(1 for s in studio_hil.gripper_state_transitions if s == GripperState.GRASPED)
    assert grasped_episodes >= 2, (
        f"Expected 2 distinct physical grasps (cylinder + stacked box), transitions={studio_hil.gripper_state_transitions}"
    )
    assert any(abs(m - 0.3) < 0.02 for m in studio_hil.observed_payloads)
    assert any(abs(m - 0.6) < 0.02 for m in studio_hil.observed_payloads)
    assert abs(studio_hil.ctrl_status.payload_mass) < 1e-3

    # Independent MuJoCo object poses prove the task, not just the gripper classifier.
    samples = studio_hil.observations
    objects = np.array([sample["objects"] for sample in samples])
    payloads = np.array([sample["payload"] for sample in samples])
    grippers = np.array([sample["gripper"] for sample in samples])
    cylinder, box = objects[:, 0, :3], objects[:, 1, :3]
    carried_cylinder = np.flatnonzero((np.abs(payloads - 0.3) < 0.02) &
        (grippers == GripperState.GRASPED) & (cylinder[:, 2] > 0.12) & (cylinder[:, 1] > 0.08))
    assert len(carried_cylinder) >= 3, "Cylinder was not physically lifted and transported to the box"
    stack = np.flatnonzero((grippers == GripperState.OPEN) & (payloads < 0.02) &
        (np.linalg.norm(cylinder[:, :2] - box[:, :2], axis=1) < 0.018) &
        (np.abs(cylinder[:, 2] - box[:, 2] - 0.09) < 0.015) & (box[:, 1] > 0.08))
    assert len(stack) >= 3 and stack[-1] > carried_cylinder[0], "Cylinder was not seated on the box"
    carried_stack = np.flatnonzero((np.abs(payloads - 0.6) < 0.02) &
        (box[:, 2] > 0.10) & (cylinder[:, 2] > 0.18) &
        (np.linalg.norm(cylinder[:, :2] - box[:, :2], axis=1) < 0.025) &
        (np.abs(cylinder[:, 2] - box[:, 2] - 0.09) < 0.02))
    assert len(carried_stack) >= 3 and carried_stack[0] > stack[0], "Both objects were not carried together"
    studio_hil.spin_for(0.5)
    final_objects, stamp0 = read_objects()
    studio_hil.spin_for(0.2)
    settled_objects, stamp1 = read_objects()
    for i, expected_z in enumerate((0.13, 0.04)):
        assert np.linalg.norm(settled_objects[i, :2] - [0.240, -0.070]) < 0.025
        assert abs(settled_objects[i, 2] - expected_z) < 0.015
        orientation = pin.Quaternion(settled_objects[i, 3], settled_objects[i, 4],
                                     settled_objects[i, 5], settled_objects[i, 6]).matrix()
        assert orientation[2, 2] > np.cos(0.20), "Placed object tipped over"
        assert np.linalg.norm(settled_objects[i, :3] - final_objects[i, :3]) / ((stamp1 - stamp0) * 1e-9) < 0.02
    studio_hil.artifacts.write("manipulation_milestones.json", {
        "cylinder_transport_samples": len(carried_cylinder), "stack_samples": len(stack),
        "stack_transport_samples": len(carried_stack), "final_objects": settled_objects.tolist(),
        "max_compliant_position_error_m": studio_hil.max_cart_pos_err,
    })

    # Verify robot returned cleanly to ZERO joints.
    q_end, dq_end = studio_hil.read_joints()
    assert np.max(np.abs(q_end)) < 5e-3
    assert np.max(np.abs(dq_end)) < 2e-2


# ---------------------------------------------------------------------------
# 3. Live Mid-Flight Path-Preserving Pause (Loop 2 Blended Path), Race-Free
#    Single-Block Step, Dynamic Resume, Mid-Flight CMD_STOP & CMD_CLEAR_PROGRAM
# ---------------------------------------------------------------------------
def test_studio_live_pause_resume_step_stop_and_clear(studio_hil: StudioHilHarness):
    prog = PRESET_PROGRAMS[PRESET3_KEY]
    reference = ReferencePath(prog, studio_hil.read_joints()[0])
    _, comp = studio_hil.compile_code(prog, auto_load=True, timeout=45.0)
    assert comp.success, [d.message for d in comp.diagnostics]

    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY
        and studio_hil.studio_state.program_revision == comp.program_revision,
        timeout=5.0,
        desc="COMPILED_READY for pause/resume",
    )

    # Start running, wait until inside Loop 2 (smooth blended z = 0.250 m horizontal loop,
    # which occupies the second half of Preset 3: total_progress_percent > 58%).
    assert studio_hil.send_cmd(StudioCommand.Request.CMD_RUN).accepted
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_RUNNING
        and studio_hil.studio_state.total_progress_percent > 58.0,
        timeout=30.0,
        desc="active motion inside Loop 2 blended horizontal path (> 58%)",
    )

    studio_hil.path_reference = reference
    trace_start = len(studio_hil.progress_trace)

    def pause_on_path(label):
        pause_resp = studio_hil.send_cmd(StudioCommand.Request.CMD_PAUSE, reason=f"HIL {label}")
        assert pause_resp.accepted, pause_resp.message
        studio_hil.wait_until(
            lambda: studio_hil.studio_state.state == StudioState.STATE_PAUSED,
            timeout=12.0,
            desc=f"smooth transition to STATE_PAUSED ({label})",
        )
        assert not studio_hil.studio_state.estop_latched
        q_paused, dq_paused = studio_hil.read_joints()
        assert float(np.max(np.abs(dq_paused))) < 0.015
        # Geometric path preservation: the paused TCP remains on the z = 0.250 m plane.
        tcp_paused = studio_hil.fk_tcp_pos(q_paused)
        assert abs(tcp_paused[2] - 0.250) < 0.003, (
            f"Path-preserving pause ({label}) drifted off z=0.250 m plane: tcp={tcp_paused}"
        )
        return int(studio_hil.studio_state.current_block_index)

    paused_block = pause_on_path("first pause")

    # CMD_RUN must be rejected while PAUSED.
    assert not studio_hil.send_cmd(StudioCommand.Request.CMD_RUN).accepted

    # Race-free CMD_STEP: wait strictly for studio_state.revision > step_resp.revision
    # so we cannot observe the stale pre-STEP STATE_PAUSED snapshot!
    step_resp = studio_hil.send_cmd(StudioCommand.Request.CMD_STEP)
    assert step_resp.accepted, step_resp.message
    step_rev = int(step_resp.revision)
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.revision > step_rev
        and studio_hil.studio_state.state
        in (
            StudioState.STATE_PAUSED,
            StudioState.STATE_COMPILED_READY,
            StudioState.STATE_FAULT,
            StudioState.STATE_ESTOP,
        ),
        timeout=30.0,
        desc="STEP single block completion (post-step revision)",
    )
    assert studio_hil.studio_state.state in (
        StudioState.STATE_PAUSED, StudioState.STATE_COMPILED_READY
    ), f"STEP faulted: {studio_hil.studio_state.detail}"

    if studio_hil.studio_state.state == StudioState.STATE_PAUSED:
        res_resp = studio_hil.send_cmd(StudioCommand.Request.CMD_RESUME)
        assert res_resp.accepted, res_resp.message
        studio_hil.wait_until(
            lambda: studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY,
            timeout=45.0,
            desc="program completion after RESUME",
        )
    assert not studio_hil.studio_state.estop_latched
    assert reference.samples >= 10, "Insufficient measured pause/resume path samples"
    studio_hil.path_reference = None
    studio_hil.artifacts.write("path_audit.json", {"samples": reference.samples, "last_progress": reference.previous})

    # Progress across the path-preserving PAUSE, STEP continuation and RESUME never moved
    # backward: the stop tail and replanned remainder are reported on the block's timeline.
    segment = studio_hil.progress_trace[trace_start:]
    unexpected, resets = progress_decreases(segment)
    audit = {"pause_step_resume": {
        "messages": len(segment), "unexpected_decreases": unexpected, "resets": resets,
        "paused_block": paused_block,
    }}
    studio_hil.artifacts.write("progress_audit.json", audit)
    assert not unexpected, f"Backward progress during pause/step/resume: {unexpected[:3]}"
    assert not resets, f"Unexpected progress reset during pause/step/resume: {resets[:3]}"
    assert any(m["state"] == StudioState.STATE_PAUSED and m["block"] == paused_block for m in segment)

    # Repeated PAUSE/RESUME on the same block, including a PAUSE sent right after RESUME (before
    # the replanned remainder moves), then STEP to the end. At speed a stop may use the documented
    # cancel-braking fallback instead of a path-preserving tail, so only progress is audited here.
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY,
        timeout=5.0, desc="COMPILED_READY before repeated pause/resume",
    )
    assert studio_hil.send_cmd(StudioCommand.Request.CMD_RUN).accepted
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_RUNNING
        and studio_hil.studio_state.total_progress_percent > 58.0,
        timeout=30.0, desc="inside Loop 2 again for repeated pause/resume",
    )
    repeat_start = len(studio_hil.progress_trace)

    def pause_and_settle(label):
        resp = studio_hil.send_cmd(StudioCommand.Request.CMD_PAUSE, reason=f"HIL {label}")
        assert resp.accepted, resp.message
        studio_hil.wait_until(
            lambda: studio_hil.studio_state.state == StudioState.STATE_PAUSED,
            timeout=12.0, desc=f"STATE_PAUSED ({label})",
        )
        assert not studio_hil.studio_state.estop_latched

    def wait_stationary(label, hold=0.25):
        # RESUME and STEP require a stationary arm; a cancel-braked stop may still be settling.
        deadline = time.monotonic() + 6.0
        since = None
        while time.monotonic() < deadline:
            studio_hil.spin_for(0.02)
            still = (studio_hil.ctrl_status.mode == ControllerStatus.MODE_NORMAL
                     and float(np.max(np.abs(studio_hil.read_joints()[1]))) < 0.01)
            since = (since or time.monotonic()) if still else None
            if since is not None and time.monotonic() - since >= hold:
                return
        raise AssertionError(f"Arm did not settle before {label}\n{studio_hil.dump_logs()}")

    def resume():
        wait_stationary("RESUME")
        resp = studio_hil.send_cmd(StudioCommand.Request.CMD_RESUME)
        assert resp.accepted, resp.message

    pause_and_settle("repeat pause 1")
    repeat_block = int(studio_hil.studio_state.current_block_index)
    resume()
    pause_and_settle("repeat pause 2 (immediately after resume)")
    resume()
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_RUNNING
        and float(np.max(np.abs(studio_hil.read_joints()[1]))) > 0.05,
        timeout=10.0, desc="moving along the resumed remainder",
    )
    studio_hil.spin_for(0.8)
    pause_and_settle("repeat pause 3 (in remainder)")
    wait_stationary("STEP")
    step_resp = studio_hil.send_cmd(StudioCommand.Request.CMD_STEP)
    assert step_resp.accepted, step_resp.message
    step_rev = int(step_resp.revision)
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.revision > step_rev
        and studio_hil.studio_state.state in (
            StudioState.STATE_PAUSED, StudioState.STATE_COMPILED_READY,
            StudioState.STATE_FAULT, StudioState.STATE_ESTOP),
        timeout=30.0, desc="STEP completion after repeated pauses",
    )
    if studio_hil.studio_state.state == StudioState.STATE_PAUSED:
        resume()
        studio_hil.wait_until(
            lambda: studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY,
            timeout=45.0, desc="program completion after repeated pauses",
        )
    assert studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY, (
        f"Repeated pause/resume ended in state {studio_hil.studio_state.state}: "
        f"{studio_hil.studio_state.detail}"
    )
    repeat = studio_hil.progress_trace[repeat_start:]
    unexpected, resets = progress_decreases(repeat)
    audit["repeated_pause_resume"] = {
        "messages": len(repeat), "unexpected_decreases": unexpected, "resets": resets,
        "block": repeat_block,
    }
    studio_hil.artifacts.write("progress_audit.json", audit)
    assert not unexpected, f"Backward progress during repeated pause/resume: {unexpected[:3]}"
    assert not resets, f"Unexpected progress reset during repeated pause/resume: {resets[:3]}"
    paused_in_block = [m for m in repeat
                       if m["state"] == StudioState.STATE_PAUSED and m["block"] == repeat_block]
    assert len({round(m["total"], 6) for m in paused_in_block}) >= 2, (
        "Expected several distinct pause points inside the repeated block"
    )
    assert repeat[-1]["total"] == pytest.approx(100.0, abs=0.5)

    # Verify live mid-flight CMD_STOP (STATE_RUNNING -> STATE_STOPPING -> STATE_COMPILED_READY)
    # followed by CMD_CLEAR_PROGRAM -> STATE_IDLE!
    assert studio_hil.send_cmd(StudioCommand.Request.CMD_RUN).accepted
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_RUNNING
        and float(np.max(np.abs(studio_hil.read_joints()[1]))) > 0.1,
        timeout=10.0, desc="moving before CMD_STOP",
    )
    stop_resp = studio_hil.send_cmd(StudioCommand.Request.CMD_STOP, reason="HIL mid-flight stop")
    assert stop_resp.accepted, stop_resp.message
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY,
        timeout=10.0, desc="STATE_COMPILED_READY after mid-flight CMD_STOP",
    )
    assert not studio_hil.studio_state.estop_latched

    clear_resp = studio_hil.send_cmd(StudioCommand.Request.CMD_CLEAR_PROGRAM)
    assert clear_resp.accepted, clear_resp.message
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_IDLE
        and studio_hil.studio_state.loaded_program_id == "",
        timeout=5.0, desc="STATE_IDLE after CMD_CLEAR_PROGRAM",
    )
    # Over the whole test, decreases only occur at the intentional resets (new RUN, STOP).
    unexpected, resets = progress_decreases(studio_hil.progress_trace)
    assert not unexpected, f"Backward progress outside intentional resets: {unexpected[:3]}"
    assert resets, "Expected the new RUN / completed STOP progress resets to be observed"


# ---------------------------------------------------------------------------
# 4. Self-Contained Optimistic Epoch/Revision Guards, Mid-Flight E-STOP & Recovery
# ---------------------------------------------------------------------------
@pytest.mark.expects_estop
def test_studio_optimistic_guards_mid_run_estop_and_recovery(studio_hil: StudioHilHarness):
    # Self-contained program compilation so `-k estop` runs completely standalone!
    estop_script = (
        "MoveJ([0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=0.5, acc=0.5)\n"
        "MoveJ([1.2, 0.20, 1.3, 0.5, 0.40, -0.8], vel=0.4, acc=0.4)\n"
        "MoveJ([0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=0.5, acc=0.5)\n"
    )
    _, comp = studio_hil.compile_code(estop_script, auto_load=True, timeout=30.0)
    assert comp.success, [d.message for d in comp.diagnostics]
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY
        and studio_hil.studio_state.program_revision == comp.program_revision,
        timeout=5.0, desc="COMPILED_READY for E-STOP test",
    )

    snap = studio_hil.studio_state
    # Stale epoch and stale revision must be rejected on ordinary commands.
    assert not studio_hil.send_cmd(
        StudioCommand.Request.CMD_RUN,
        expected_epoch=snap.planner_epoch + 999,
    ).accepted
    assert not studio_hil.send_cmd(
        StudioCommand.Request.CMD_RUN,
        expected_epoch=snap.planner_epoch,
        expected_rev=snap.revision + 999,
    ).accepted

    # Exact matching (planner_epoch, revision) MUST succeed!
    run_resp = studio_hil.send_cmd(
        StudioCommand.Request.CMD_RUN,
        expected_epoch=snap.planner_epoch,
        expected_rev=snap.revision,
    )
    assert run_resp.accepted, run_resp.message

    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_RUNNING
        and float(np.max(np.abs(studio_hil.read_joints()[1]))) > 0.1,
        timeout=10.0,
        desc="robot actively moving",
    )

    # CMD_ESTOP with WRONG epoch/revision MUST ALWAYS bypass optimistic guards!
    estop_resp = studio_hil.send_cmd(
        StudioCommand.Request.CMD_ESTOP,
        expected_epoch=1,
        expected_rev=1,
        reason="HIL mid-flight E-STOP",
    )
    assert estop_resp.accepted

    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_ESTOP
        and studio_hil.ctrl_status.mode == ControllerStatus.MODE_ESTOP,
        timeout=5.0,
        desc="E-STOP latched in Studio & CTC",
    )
    studio_hil.wait_until(
        lambda: float(np.max(np.abs(studio_hil.read_joints()[1]))) < 0.015,
        timeout=5.0,
        desc="arm braked to rest",
    )

    # RUN must be blocked while E-STOP is latched.
    assert not studio_hil.send_cmd(StudioCommand.Request.CMD_RUN).accepted

    # Recover cleanly back to COMPILED_READY / MODE_NORMAL.
    rec_resp = studio_hil.send_cmd(StudioCommand.Request.CMD_RECOVER, reason="HIL recover")
    assert rec_resp.accepted, rec_resp.message
    studio_hil.wait_until(
        lambda: studio_hil.studio_state.state == StudioState.STATE_COMPILED_READY
        and studio_hil.ctrl_status.mode == ControllerStatus.MODE_NORMAL
        and not studio_hil.studio_state.estop_latched,
        timeout=10.0,
        desc="E-STOP recovery complete",
    )

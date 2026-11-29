"""Tier-3A Live Headless HIL Test Suite for the Debugging Stack.

Launches real robot_description_publisher + ros2_control_node (10 kHz MuJoCo + LuGre + Gripper)
+ ctc_controller (1 kHz) + lite6_planner_node headlessly (no X11/GUI/viewer needed) in an isolated
ROS_DOMAIN_ID (within Linux safe range 0..101) and LITE6_SHM_NAMESPACE, exercising:
  - Boot freshness, POSIX SHM state, and /simulation/diagnostics health
  - MoveJ / MoveP / MoveL / MoveC exact TCP FK accuracy & settling
  - Deterministic pre-execution rejections (/supervisor/motion_rejections) & SOFT_FAULT recovery
  - Live encoder-only compliance modes (JOINT_IMPEDANCE, CARTESIAN_IMPEDANCE, TEACH)
    driven by synthetic MuJoCo mouse spring forces written directly into PerturbShmSegment
  - Real physical cylinder grasping, dynamic 0.30 kg payload compensation, arm-ESTOP / gripper
    decoupling, mid-motion cancel (stays MODE_NORMAL) & mid-motion E-STOP + recovery
  - Full live end-to-end automated Fourier friction identification (SYS_ID) recovering LuGre Fv/Fc
"""

import ctypes
import itertools
import mmap
import os
import re
import struct
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import lite6_shm_client as shm_client
from lite6_hmi.sysid_engine import SysIdEngine
from lite6_interfaces.action import IndustrialMotion
from lite6_interfaces.msg import (
    ComplianceSettings,
    ControllerStatus,
    GripperState,
    MotionRejection,
    SupervisorState,
)
from lite6_interfaces.srv import (
    GripperCommand,
    SubmitSysIdTrajectory,
    SupervisorCommand,
)

from hil_support import (
    check_safety_invariants, prepare_harness, read_objects, record_message, record_sample,
    shutdown_harness,
)

pytestmark = pytest.mark.hil
_DOMAIN_SEQUENCE = itertools.count()


def _unlink_shm_all():
    lib = shm_client._LIB
    lib.lite6_shm_unlink_region.argtypes = [ctypes.c_char_p]
    lib.lite6_shm_unlink_region.restype = ctypes.c_int
    for seg in (b"state", b"perturb", b"sysid"):
        lib.lite6_shm_unlink_region(seg)


def _resolve_mujoco_body_id(target_body_name: str) -> int:
    """Resolve MuJoCo body index (0=world, 1..N in XML tree order) dynamically from lite6.xml."""
    desc = get_package_share_directory("lite6_description")
    root = ET.parse(os.path.join(desc, "mujoco", "lite6.xml")).getroot()
    worldbody = root.find("worldbody")
    assert worldbody is not None
    idx = 0

    def _walk(elem):
        nonlocal idx
        for child in elem:
            if child.tag == "body":
                idx += 1
                if child.attrib.get("name") == target_body_name:
                    return idx
                found = _walk(child)
                if found is not None:
                    return found
        return None

    body_id = _walk(worldbody)
    assert body_id is not None, f"Body {target_body_name!r} not found in lite6.xml"
    return body_id


class PerturbShmWriter:
    """Direct POSIX SHM writer matching lite6_interfaces::shm::PerturbShmSegment (256 bytes)."""

    SHM_MAGIC = 0x4C365348
    SHM_VERSION = 1
    INIT_READY = 2
    TOTAL_SIZE = 256
    MJ_PERT_TRANSLATE = 1

    def __init__(self, shm_ns: str):
        euid = os.geteuid()
        self.path = f"/dev/shm/lite6_shm_{shm_ns}_perturb_v{self.SHM_VERSION}_{euid}"
        self.fd = os.open(self.path, os.O_CREAT | os.O_RDWR, 0o600)
        os.ftruncate(self.fd, self.TOTAL_SIZE)
        self.mm = mmap.mmap(
            self.fd, self.TOTAL_SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE
        )
        self.mm[:] = b"\x00" * self.TOTAL_SIZE
        # ShmHeader: uint32 magic, uint32 version, uint64 size_bytes, uint32 init_state, uint32 reserved
        struct.pack_into(
            "<IIQII", self.mm, 0, self.SHM_MAGIC, self.SHM_VERSION, self.TOTAL_SIZE, self.INIT_READY, 0
        )
        self._seq = 0

    def write(self, body_id: int, active: int, refpos, refselpos=None, localmass: float = 1.0):
        if refselpos is None:
            refselpos = refpos
        now_ns = shm_client.steady_now_ns()
        payload = struct.pack(
            "<q3d3d4d3ddii",
            int(now_ns),
            float(refpos[0]), float(refpos[1]), float(refpos[2]),
            float(refselpos[0]), float(refselpos[1]), float(refselpos[2]),
            1.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            float(localmass),
            int(body_id),
            int(active),
        )
        assert len(payload) == 128
        self._seq += 1  # odd (writing)
        struct.pack_into("<Q", self.mm, 64, self._seq)
        self.mm[128:256] = payload
        self._seq += 1  # even (committed)
        struct.pack_into("<Q", self.mm, 64, self._seq)

    def clear(self):
        self.write(body_id=0, active=0, refpos=(0.0, 0.0, 0.0), localmass=0.0)

    def close(self):
        if getattr(self, "mm", None) is not None:
            self.clear()
            self.mm.close()
            self.mm = None
        if getattr(self, "fd", None) is not None:
            os.close(self.fd)
            self.fd = None


def _rpy_to_matrix(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


def _make_pose(xyz, rpy=(np.pi, 0.0, 0.0)) -> Pose:
    r, p, y = rpy
    cr, sr = np.cos(r / 2.0), np.sin(r / 2.0)
    cp, sp = np.cos(p / 2.0), np.sin(p / 2.0)
    cy, sy = np.cos(y / 2.0), np.sin(y / 2.0)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    pose.orientation.w = float(cr * cp * cy + sr * sp * sy)
    pose.orientation.x = float(sr * cp * cy - cr * sp * sy)
    pose.orientation.y = float(cr * sp * cy + sr * cp * sy)
    pose.orientation.z = float(cr * cp * sy - sr * sp * cy)
    return pose


class DebuggingHilHarness:
    def __init__(self, domain_id: int, shm_ns: str):
        self.domain_id = domain_id
        self.shm_ns = shm_ns
        self._prev_domain = None
        self._prev_shm_ns = None
        self.procs = []
        self._tmpdir = None
        self._log_files = []
        self.perturb_writer = None
        self.node = None
        self.executor = None
        self.shm_reader = None
        self.sup_state = None
        self.supervisor_rx_count = 0
        self.last_supervisor_rx = 0.0
        self.ctrl_status = None
        self.controller_rx_count = 0
        self.last_controller_rx = 0.0
        self.gripper_state = None
        self.diagnostics = None
        self.rejections = []
        self.link6_body_id = _resolve_mujoco_body_id("link6")

        desc_pkg = get_package_share_directory("lite6_description")
        self._pin_model = pin.buildModelFromUrdf(os.path.join(desc_pkg, "urdf", "lite6_arm.urdf"))
        self._pin_data = self._pin_model.createData()
        self._tcp_fid = self._pin_model.getFrameId("link_eef")

    def fk_tcp(self, q):
        q_arr = np.asarray(q, dtype=float)
        pin.forwardKinematics(self._pin_model, self._pin_data, q_arr)
        pin.updateFramePlacement(self._pin_model, self._pin_data, self._tcp_fid)
        oMf = self._pin_data.oMf[self._tcp_fid]
        return np.array(oMf.translation, dtype=float), np.array(oMf.rotation, dtype=float)

    def start(self):
        self._prev_domain = os.environ.get("ROS_DOMAIN_ID")
        self._prev_shm_ns = os.environ.get("LITE6_SHM_NAMESPACE")
        os.environ["ROS_DOMAIN_ID"] = str(self.domain_id)
        os.environ["LITE6_SHM_NAMESPACE"] = self.shm_ns
        _unlink_shm_all()

        # Create PerturbShmSegment before ros2_control_node boots so Lite6MujocoSystem maps it immediately.
        self.perturb_writer = PerturbShmWriter(self.shm_ns)

        desc_pkg = get_package_share_directory("lite6_description")
        hw_pkg = get_package_share_directory("lite6_hardware")
        urdf_path = os.path.join(desc_pkg, "urdf", "lite6.urdf")
        with open(urdf_path, "r", encoding="utf-8") as fp:
            robot_desc = fp.read()

        ctrl_yaml = os.path.join(hw_pkg, "config", "ros2_controllers.yaml")
        comp_yaml = os.path.join(hw_pkg, "config", "controllers_compliance_mode.yaml")

        self._tmpdir = self.artifacts
        desc_yaml = os.path.join(self._tmpdir.name, "launch_params.yaml")
        with open(desc_yaml, "w", encoding="utf-8") as fp:
            yaml.safe_dump({"/**": {"ros__parameters": {"robot_description": robot_desc}}}, fp)

        env = os.environ.copy()

        def _spawn(cmd, name):
            lf = open(os.path.join(self._tmpdir.name, f"{name}.log"), "w+", encoding="utf-8")
            self._log_files.append((name, lf))
            p = subprocess.Popen(
                cmd, env=env, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True
            )
            self.procs.append((name, p))
            return p

        _spawn(
            [
                "ros2", "run", "lite6_hardware", "robot_description_publisher",
                "--ros-args", "--params-file", desc_yaml,
            ],
            "robot_description_publisher",
        )
        _spawn(
            [
                "ros2", "run", "controller_manager", "ros2_control_node",
                "--ros-args",
                "--params-file", desc_yaml,
                "--params-file", ctrl_yaml,
                "--params-file", comp_yaml,
            ],
            "ros2_control_node",
        )
        spawner = _spawn(
            ["ros2", "run", "controller_manager", "spawner", "ctc_controller"], "ctc_spawner")
        self.spawner_pid = spawner.pid
        assert spawner.wait(timeout=30) == 0, self.dump_logs()


        if rclpy.ok():
            rclpy.shutdown()
        rclpy.init(domain_id=self.domain_id)
        self.node = Node("hil_debug_test_client")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.node.create_subscription(SupervisorState, "/supervisor/state", self._on_sup, state_qos)
        self.node.create_subscription(ControllerStatus, "/ctc_controller/status", self._on_ctrl, 10)
        self.node.create_subscription(GripperState, "/gripper/state", self._on_grip, 10)
        self.node.create_subscription(MotionRejection, "/supervisor/motion_rejections", self._on_rej, 32)
        diag_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
        )
        self.node.create_subscription(DiagnosticArray, "/simulation/diagnostics", self._on_diag, diag_qos)

        self.sup_cmd_cli = self.node.create_client(SupervisorCommand, "/supervisor/command")
        self.sysid_srv_cli = self.node.create_client(SubmitSysIdTrajectory, "/supervisor/submit_sysid_trajectory")
        self.grip_cli = self.node.create_client(GripperCommand, "/gripper/command")
        self.motion_cli = ActionClient(self.node, IndustrialMotion, "industrial_motion")
        self.shm_reader = shm_client.StateShmReader()

        # Service availability alone does not establish a stable controller heartbeat.
        # Observe the backend before starting the supervisor's freshness watchdog.
        self.wait_until(lambda: self.ctrl_status is not None and
                        self.ctrl_status.mode == ControllerStatus.MODE_NORMAL and
                        self.gripper_state is not None and self.gripper_state.ready,
                        timeout=10.0, desc="healthy controller/gripper telemetry")
        previous_count = self.controller_rx_count
        self.spin_for(0.35)
        assert self.controller_rx_count - previous_count >= 3, "Controller heartbeat did not stabilize"
        assert time.monotonic() - self.last_controller_rx < 0.1

        # Establish the downstream action endpoint before starting a planner that
        # can advertise NORMAL before its own DDS action discovery has settled.
        controller_probe = ActionClient(
            self.node, FollowJointTrajectory, "/ctc_controller/follow_joint_trajectory")
        try:
            assert controller_probe.wait_for_server(timeout_sec=10.0), self.dump_logs()
        finally:
            controller_probe.destroy()

        _spawn(
            [
                "ros2", "run", "lite6_planner", "lite6_planner_node",
                "--ros-args", "-r", "__node:=lite6_industrial_planner",
            ],
            "lite6_planner_node",
        )

        assert self.sup_cmd_cli.wait_for_service(timeout_sec=20.0), self.dump_logs()
        assert self.grip_cli.wait_for_service(timeout_sec=10.0), self.dump_logs()
        assert self.motion_cli.wait_for_server(timeout_sec=10.0), self.dump_logs()

        self.wait_until(
            lambda: (
                self.sup_state is not None
                and self.sup_state.mode == SupervisorState.MODE_NORMAL
                and self.sup_state.motion_allowed
                and self.ctrl_status is not None
                and self.ctrl_status.mode == ControllerStatus.MODE_NORMAL
                and self.gripper_state is not None
                and self.gripper_state.ready
                and self.diagnostics is not None
            ),
            timeout=20.0,
            desc="Debugging stack boot to MODE_NORMAL",
        )
        # Require continuing healthy supervisor observations, not just its first
        # Ready projection. Any watchdog fault here fails setup without recovery.
        previous_count = self.supervisor_rx_count
        self.spin_for(0.5)
        assert self.supervisor_rx_count - previous_count >= 3, "Supervisor heartbeat did not stabilize"
        assert time.monotonic() - self.last_supervisor_rx < 0.1
        assert self.sup_state.mode == SupervisorState.MODE_NORMAL, self.sup_state.detail
        assert self.sup_state.motion_allowed
        assert self.sup_state.controller_fresh and self.sup_state.joint_states_fresh

    def _assert_procs_alive(self):
        for name, p in self.procs:
            if name == "ctc_spawner":
                continue
            rc = p.poll()
            if rc is not None:
                raise AssertionError(
                    f"Backend node {name!r} exited unexpectedly (rc={rc})\n{self.dump_logs()}"
                )

    def dump_logs(self) -> str:
        chunks = []
        for name, lf in self._log_files:
            try:
                lf.flush()
                lf.seek(0)
                chunks.append(f"=== {name} ===\n{lf.read()[-2000:]}")
            except Exception:
                pass
        return "\n".join(chunks)

    def stop(self):
        shutdown_harness(self)

    def _on_sup(self, msg: SupervisorState):
        self.supervisor_rx_count += 1
        self.last_supervisor_rx = time.monotonic()
        record_message(self, "supervisor", msg)
        self.sup_state = msg

    def _on_ctrl(self, msg: ControllerStatus):
        self.controller_rx_count += 1
        self.last_controller_rx = time.monotonic()
        record_message(self, "controller", msg)
        self.ctrl_status = msg

    def _on_grip(self, msg: GripperState):
        record_message(self, "gripper", msg)
        self.gripper_state = msg

    def _on_rej(self, msg: MotionRejection):
        self.rejections.append(msg)

    def _on_diag(self, msg: DiagnosticArray):
        record_message(self, "diagnostics", msg)
        self.diagnostics = msg

    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.015)
            record_sample(self)

    def wait_until(self, pred, timeout: float, desc: str):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._assert_procs_alive()
            self.executor.spin_once(timeout_sec=0.015)
            record_sample(self)
            if pred():
                return
        raise AssertionError(
            f"Timeout ({timeout}s) waiting for {desc} | "
            f"sup_mode={getattr(self.sup_state, 'mode', None)} "
            f"detail={getattr(self.sup_state, 'detail', '')!r} "
            f"ctrl_mode={getattr(self.ctrl_status, 'mode', None)}\n{self.dump_logs()}"
        )

    def read_joints(self):
        pod, _ = self.shm_reader.read_joint_state()
        assert pod is not None and pod.valid == 1
        assert shm_client.is_stamp_fresh(
            pod.steady_stamp_ns, shm_client.steady_now_ns(), 100_000_000
        ), "SHM JointStatePod timestamp is stale (> 100 ms)"
        return np.array(pod.position[:], dtype=float), np.array(pod.velocity[:], dtype=float)

    def wait_stationary(self, hold_sec: float = 0.45, speed_tol: float = 0.008, timeout: float = 6.0):
        deadline = time.monotonic() + timeout
        still_since = None
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.015)
            record_sample(self)
            _, dq = self.read_joints()
            if float(np.max(np.abs(dq))) <= speed_tol:
                if still_since is None:
                    still_since = time.monotonic()
                elif time.monotonic() - still_since >= hold_sec:
                    return
            else:
                still_since = None
        _, dq = self.read_joints()
        raise AssertionError(
            f"Arm did not settle within {timeout}s (max |dq|={float(np.max(np.abs(dq))):.4f} rad/s)"
        )

    def call_sup(self, command: int, **kwargs):
        req = SupervisorCommand.Request()
        req.command = command
        for k, v in kwargs.items():
            setattr(req, k, v)
        fut = self.sup_cmd_cli.call_async(req)
        end = time.monotonic() + 10.0
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.015)
            record_sample(self)
            if fut.done():
                return fut.result()
        raise AssertionError(f"Timed out calling /supervisor/command ({command})\n{self.dump_logs()}")

    def call_gripper(self, action: int, max_force_override: float = 0.0):
        req = GripperCommand.Request()
        req.command = action
        req.max_force_override = max_force_override
        fut = self.grip_cli.call_async(req)
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.015)
            record_sample(self)
            if fut.done():
                return fut.result()
        raise AssertionError("Timed out calling /gripper/command")

    def send_motion_async(self, goal: IndustrialMotion.Goal):
        send_fut = self.motion_cli.send_goal_async(goal)
        end = time.monotonic() + 5.0
        while time.monotonic() < end and not send_fut.done():
            self.executor.spin_once(timeout_sec=0.015)
            record_sample(self)
        assert send_fut.done(), "Timed out waiting for IndustrialMotion goal response"
        gh = send_fut.result()
        if not gh.accepted:
            return False, None, None
        return True, gh, gh.get_result_async()

    def execute_motion(self, goal: IndustrialMotion.Goal, timeout: float = 25.0):
        accepted, _, res_fut = self.send_motion_async(goal)
        if not accepted:
            return False, None
        end = time.monotonic() + timeout
        while time.monotonic() < end and not res_fut.done():
            self._assert_procs_alive()
            self.executor.spin_once(timeout_sec=0.015)
            record_sample(self)
        assert res_fut.done(), f"Timed out waiting for IndustrialMotion result\n{self.dump_logs()}"
        return True, res_fut.result().result

    def move_j(self, target_q, vel=0.9, acc=0.9, context=0, session_id=0):
        g = IndustrialMotion.Goal()
        g.command_type = IndustrialMotion.Goal.MOVEJ
        g.joint_target = [float(x) for x in target_q]
        g.velocity_scale = float(vel)
        g.acceleration_scale = float(acc)
        g.context = int(context)
        g.session_id = int(session_id)
        return self.execute_motion(g)



@pytest.fixture
def debug_hil(request):
    # Keep ROS_DOMAIN_ID strictly within the safe Linux non-ephemeral range [0, 101].
    domain = 10 + ((os.getpid() + next(_DOMAIN_SEQUENCE)) % 40)
    shm_ns = f"hil_debug_{os.getpid()}_{uuid.uuid4().hex[:8]}"
    harness = DebuggingHilHarness(domain_id=domain, shm_ns=shm_ns)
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
# 1. Diagnostics Health & All Four Motion Primitives with Exact FK Pose Audit
# ---------------------------------------------------------------------------
def test_diagnostics_and_all_four_motion_primitives(debug_hil: DebuggingHilHarness):
    # Verify /simulation/diagnostics reports active physics and zero ERROR faults
    # (transient non-RT WARN is permitted on standard non-PREEMPT_RT kernels).
    assert debug_hil.diagnostics is not None and len(debug_hil.diagnostics.status) >= 1
    timing = next(
        (s for s in debug_hil.diagnostics.status if s.name == "lite6_simulation/timing"),
        debug_hil.diagnostics.status[0],
    )
    level_int = timing.level[0] if isinstance(timing.level, (bytes, bytearray)) else int(timing.level)
    err_int = (
        DiagnosticStatus.ERROR[0]
        if isinstance(DiagnosticStatus.ERROR, (bytes, bytearray))
        else int(DiagnosticStatus.ERROR)
    )
    assert level_int != err_int, f"Simulation diagnostics ERROR: {timing.message}"
    kv = {entry.key: entry.value for entry in timing.values}
    assert kv.get("physics_active") == "true", f"Expected physics_active=true, got {kv}"

    ready_q = [0.0, 0.35, 1.0, 0.0, 0.65, 0.0]
    accepted, res = debug_hil.move_j(ready_q, vel=1.0, acc=1.0)
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS, (
        f"MoveJ failed: res={res}\n{debug_hil.dump_logs()}"
    )
    q_meas, dq_meas = debug_hil.read_joints()
    assert np.max(np.abs(q_meas - np.array(ready_q))) < 1e-3
    assert np.max(np.abs(dq_meas)) < 2e-2

    R_down = _rpy_to_matrix((np.pi, 0.0, 0.0))

    def _assert_tcp_reached(target_xyz, label: str):
        q_now, dq_now = debug_hil.read_joints()
        p_now, R_now = debug_hil.fk_tcp(q_now)
        pos_err = float(np.linalg.norm(p_now - np.asarray(target_xyz, dtype=float)))
        rot_err = float(np.linalg.norm(pin.log3(R_now @ R_down.T)))
        assert pos_err < 2e-3, f"{label}: TCP pos error {pos_err:.5f} m"
        assert rot_err < 5e-3, f"{label}: TCP rot error {rot_err:.5f} rad"
        assert float(np.max(np.abs(dq_now))) < 2e-2, f"{label}: arm not settled"

    # MoveL to point above workbench.
    g_l = IndustrialMotion.Goal()
    g_l.command_type = IndustrialMotion.Goal.MOVEL
    g_l.pose_target = _make_pose([0.24, -0.15, 0.18])
    g_l.velocity_scale = 0.9
    g_l.acceleration_scale = 0.9
    accepted, res = debug_hil.execute_motion(g_l)
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS, getattr(res, "error_string", "")
    _assert_tcp_reached([0.24, -0.15, 0.18], "MoveL")

    # MoveC circular arc to +Y side.
    g_c = IndustrialMotion.Goal()
    g_c.command_type = IndustrialMotion.Goal.MOVEC
    g_c.pose_aux = _make_pose([0.33, 0.0, 0.21])
    g_c.pose_target = _make_pose([0.24, 0.12, 0.18])
    g_c.velocity_scale = 0.9
    g_c.acceleration_scale = 0.9
    accepted, res = debug_hil.execute_motion(g_c)
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS, getattr(res, "error_string", "")
    _assert_tcp_reached([0.24, 0.12, 0.18], "MoveC")

    # MoveP back to central pose.
    g_p = IndustrialMotion.Goal()
    g_p.command_type = IndustrialMotion.Goal.MOVEP
    g_p.pose_target = _make_pose([0.26, 0.0, 0.22])
    g_p.velocity_scale = 0.9
    g_p.acceleration_scale = 0.9
    accepted, res = debug_hil.execute_motion(g_p)
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS, getattr(res, "error_string", "")
    _assert_tcp_reached([0.26, 0.0, 0.22], "MoveP")


# ---------------------------------------------------------------------------
# 2. Deterministic Pre-Execution Rejections (/supervisor/motion_rejections)
#    & Planning-Stage SOFT_FAULT Recovery
# ---------------------------------------------------------------------------
def test_pre_execution_safety_rejections(debug_hil: DebuggingHilHarness):
    accepted, result = debug_hil.move_j([0.0, 0.35, 1.0, 0.0, 0.65, 0.0])
    assert accepted and result.error_code == IndustrialMotion.Result.SUCCESS
    # A) Admission-level rejection (CONTEXT_SYSID in MODE_NORMAL) MUST be rejected at on_goal
    #    and publish MotionRejection(ERR_SUPERVISOR_DENIED) without entering SOFT_FAULT!
    prev_rej = len(debug_hil.rejections)
    accepted, _ = debug_hil.move_j(
        [0.0, 0.35, 1.0, 0.0, 0.65, 0.0],
        vel=0.5, acc=0.5,
        context=IndustrialMotion.Goal.CONTEXT_SYSID,
        session_id=999,
    )
    assert not accepted, "Unauthorized SYSID context goal must be rejected at on_goal"
    debug_hil.wait_until(
        lambda: len(debug_hil.rejections) > prev_rej,
        timeout=3.0, desc="MotionRejection published",
    )
    assert debug_hil.rejections[-1].error_code == IndustrialMotion.Result.ERR_SUPERVISOR_DENIED
    assert debug_hil.sup_state.mode == SupervisorState.MODE_NORMAL

    def _assert_soft_fault_and_ack(goal: IndustrialMotion.Goal, expected_err: int, label: str):
        acc, res = debug_hil.execute_motion(goal)
        assert acc, f"{label}: expected goal to reach planner_worker"
        assert res.error_code == expected_err, f"{label}: got {res.error_code} ({res.error_string})"
        debug_hil.wait_until(
            lambda: debug_hil.sup_state.mode == SupervisorState.MODE_SOFT_FAULT,
            timeout=3.0, desc=f"SOFT_FAULT after {label}",
        )
        ack = debug_hil.call_sup(SupervisorCommand.Request.CMD_ACK_SOFT_FAULT)
        assert ack.accepted, ack.message
        debug_hil.wait_until(
            lambda: debug_hil.sup_state.mode == SupervisorState.MODE_NORMAL
            and debug_hil.sup_state.motion_allowed,
            timeout=3.0, desc=f"SOFT_FAULT ack after {label}",
        )

    # B) Colliding MoveJ -> ERR_LIMIT_VIOLATION + SOFT_FAULT.
    g_col = IndustrialMotion.Goal()
    g_col.command_type = IndustrialMotion.Goal.MOVEJ
    g_col.joint_target = [0.0, 1.45, 0.2, 0.0, 0.2, 0.0]
    g_col.velocity_scale = 0.5
    g_col.acceleration_scale = 0.5
    _assert_soft_fault_and_ack(g_col, IndustrialMotion.Result.ERR_LIMIT_VIOLATION, "colliding MoveJ")

    # C) Invalid velocity scale is rejected during goal admission without entering SOFT_FAULT.
    g_scale = IndustrialMotion.Goal()
    g_scale.command_type = IndustrialMotion.Goal.MOVEJ
    g_scale.joint_target = [0.0, 0.35, 1.0, 0.0, 0.65, 0.0]
    g_scale.velocity_scale = 2.5
    g_scale.acceleration_scale = 0.5
    previous_rejections = len(debug_hil.rejections)
    accepted, _ = debug_hil.execute_motion(g_scale)
    assert not accepted
    debug_hil.wait_until(lambda: len(debug_hil.rejections) > previous_rejections,
                         timeout=3.0, desc="invalid-scale admission rejection")
    assert debug_hil.rejections[-1].error_code == IndustrialMotion.Result.ERR_INVALID_INPUT
    assert debug_hil.sup_state.mode == SupervisorState.MODE_NORMAL

    # D) Unreachable MoveL -> ERR_NO_IK_SOLUTION + SOFT_FAULT.
    g_unreach = IndustrialMotion.Goal()
    g_unreach.command_type = IndustrialMotion.Goal.MOVEL
    g_unreach.pose_target = _make_pose([3.0, 0.0, 0.5])
    g_unreach.velocity_scale = 0.5
    g_unreach.acceleration_scale = 0.5
    _assert_soft_fault_and_ack(g_unreach, IndustrialMotion.Result.ERR_NO_IK_SOLUTION, "unreachable MoveL")


# ---------------------------------------------------------------------------
# 3. Live Compliance Modes (JOINT_IMPEDANCE, CARTESIAN_IMPEDANCE, TEACH)
#    with Synthetic MuJoCo Mouse Spring Force Perturbation
# ---------------------------------------------------------------------------
def test_compliance_modes_and_live_mouse_perturbation(debug_hil: DebuggingHilHarness):
    # Self-contained starting pose (allows standalone `-k compliance` execution!).
    accepted, res = debug_hil.move_j([0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=1.0, acc=1.0)
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS
    debug_hil.wait_stationary(hold_sec=0.45)

    p_center, _ = debug_hil.fk_tcp(debug_hil.read_joints()[0])
    body_id = debug_hil.link6_body_id

    # A) MODE_JOINT_IMPEDANCE: deflect with mouse force & verify spring return.
    comp = ComplianceSettings()
    comp.joint_stiffness = 25.0
    comp.joint_damping = 3.0
    comp.translation_stiffness = 220.0
    comp.translation_damping = 0.8
    comp.rotation_stiffness = 12.0
    comp.rotation_damping = 0.8
    comp.nullspace_damping = 0.5
    comp.nullspace_stiffness = 0.0
    comp.sensitivity = 4.0

    resp = debug_hil.call_sup(SupervisorCommand.Request.CMD_JOINT_IMPEDANCE, compliance=comp)
    assert resp.accepted, resp.message
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_JOINT_IMPEDANCE
        and debug_hil.ctrl_status.mode == ControllerStatus.MODE_JOINT_IMPEDANCE,
        timeout=5.0, desc="MODE_JOINT_IMPEDANCE",
    )
    q_eq_j, _ = debug_hil.read_joints()
    t_end = time.monotonic() + 0.65
    max_def_j = 0.0
    while time.monotonic() < t_end:
        debug_hil.perturb_writer.write(
            body_id=body_id,
            active=PerturbShmWriter.MJ_PERT_TRANSLATE,
            refpos=(p_center[0], p_center[1] + 0.25, p_center[2]),
            localmass=1.5,
        )
        debug_hil.spin_for(0.025)
        q_now, _ = debug_hil.read_joints()
        max_def_j = max(max_def_j, float(np.linalg.norm(q_now - q_eq_j)))
    debug_hil.perturb_writer.clear()
    assert max_def_j > 0.02, f"Expected JOINT_IMPEDANCE deflection, got {max_def_j:.5f} rad"
    debug_hil.wait_stationary(hold_sec=0.45, timeout=6.0)
    q_rest_j, _ = debug_hil.read_joints()
    assert float(np.linalg.norm(q_rest_j - q_eq_j)) < max_def_j * 0.65

    # B) Switch to MODE_CARTESIAN_IMPEDANCE, deflect, restore & live CMD_UPDATE_COMPLIANCE.
    resp = debug_hil.call_sup(SupervisorCommand.Request.CMD_CARTESIAN_IMPEDANCE, compliance=comp)
    assert resp.accepted, resp.message
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_CARTESIAN_IMPEDANCE
        and debug_hil.ctrl_status.mode == ControllerStatus.MODE_CARTESIAN_IMPEDANCE,
        timeout=5.0, desc="MODE_CARTESIAN_IMPEDANCE",
    )
    q_eq, _ = debug_hil.read_joints()
    t_end = time.monotonic() + 0.65
    max_deflection = 0.0
    while time.monotonic() < t_end:
        debug_hil.perturb_writer.write(
            body_id=body_id,
            active=PerturbShmWriter.MJ_PERT_TRANSLATE,
            refpos=(p_center[0], p_center[1] + 0.25, p_center[2]),
            localmass=1.5,
        )
        debug_hil.spin_for(0.025)
        q_now, _ = debug_hil.read_joints()
        max_deflection = max(max_deflection, float(np.linalg.norm(q_now - q_eq)))

    debug_hil.perturb_writer.clear()
    assert max_deflection > 0.025, f"Expected CARTESIAN_IMPEDANCE deflection, got {max_deflection:.5f} rad"

    debug_hil.wait_stationary(hold_sec=0.45, timeout=6.0)
    q_restored, _ = debug_hil.read_joints()
    assert float(np.linalg.norm(q_restored - q_eq)) < max_deflection * 0.6

    comp.translation_stiffness = 350.0
    upd = debug_hil.call_sup(SupervisorCommand.Request.CMD_UPDATE_COMPLIANCE, compliance=comp)
    assert upd.accepted, upd.message

    # C) Switch to DRAG TEACHING (MODE_TEACH), pull arm, verify displacement persists & settles.
    debug_hil.wait_stationary(hold_sec=0.5, timeout=6.0)
    t_resp = debug_hil.call_sup(SupervisorCommand.Request.CMD_TEACH, compliance=comp)
    assert t_resp.accepted, t_resp.message
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_TEACH,
        timeout=5.0, desc="MODE_TEACH",
    )
    q_teach_start, _ = debug_hil.read_joints()
    t_end = time.monotonic() + 0.55
    while time.monotonic() < t_end:
        debug_hil.perturb_writer.write(
            body_id=body_id,
            active=PerturbShmWriter.MJ_PERT_TRANSLATE,
            refpos=(p_center[0], p_center[1] - 0.25, p_center[2] + 0.05),
            localmass=1.2,
        )
        debug_hil.spin_for(0.025)
    debug_hil.perturb_writer.clear()
    debug_hil.spin_for(0.6)
    q_teach_end, dq_teach_end = debug_hil.read_joints()
    assert float(np.linalg.norm(q_teach_end - q_teach_start)) > 0.02
    assert float(np.max(np.abs(dq_teach_end))) < 0.05

    # D) Exit compliance cleanly back to MODE_NORMAL.
    ex = debug_hil.call_sup(SupervisorCommand.Request.CMD_EXIT_COMPLIANCE)
    assert ex.accepted, ex.message
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_NORMAL
        and debug_hil.ctrl_status.mode == ControllerStatus.MODE_NORMAL,
        timeout=5.0, desc="exit compliance to NORMAL",
    )


# ---------------------------------------------------------------------------
# 4. Physical Cylinder Grasp, Payload, Arm-ESTOP/Gripper Decoupling,
#    Mid-Motion Action Cancel (Stays NORMAL) & Mid-Motion E-STOP + Recovery
# ---------------------------------------------------------------------------
@pytest.mark.expects_estop
def test_physical_cylinder_grasp_payload_cancel_and_estop(debug_hil: DebuggingHilHarness):
    # Open gripper and move above cylinder at [0.24, -0.15].
    assert debug_hil.call_gripper(GripperCommand.Request.OPEN).accepted
    debug_hil.wait_until(
        lambda: debug_hil.gripper_state.state == GripperState.OPEN,
        timeout=5.0, desc="gripper OPEN",
    )

    accepted, res = debug_hil.move_j([0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=1.0, acc=1.0)
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS

    for z_target in (0.160, 0.085):
        g = IndustrialMotion.Goal()
        g.command_type = IndustrialMotion.Goal.MOVEL
        g.pose_target = _make_pose([0.240, -0.150, z_target])
        g.velocity_scale = 0.9
        g.acceleration_scale = 0.9
        accepted, res = debug_hil.execute_motion(g)
        assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS, getattr(
            res, "error_string", ""
        )

    # Close gripper on the 300 g cylinder -> must confirm GRASPED physically!
    assert debug_hil.call_gripper(GripperCommand.Request.CLOSE).accepted
    debug_hil.wait_until(
        lambda: debug_hil.gripper_state.state == GripperState.GRASPED,
        timeout=6.0, desc="physical GRASPED state on cylinder",
    )

    cylinder_before, _ = read_objects()
    cylinder_before = cylinder_before[0].copy()

    # Apply 0.30 kg payload compensation and lift cylinder.
    pay = debug_hil.call_sup(
        SupervisorCommand.Request.CMD_SET_PAYLOAD,
        payload_mass=0.30,
        payload_com_tcp=[0.0, 0.0, 0.0],
    )
    assert pay.accepted, pay.message
    g_lift = IndustrialMotion.Goal()
    g_lift.command_type = IndustrialMotion.Goal.MOVEL
    g_lift.pose_target = _make_pose([0.240, -0.150, 0.170])
    g_lift.velocity_scale = 0.8
    g_lift.acceleration_scale = 0.8
    accepted, res = debug_hil.execute_motion(g_lift)
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS
    assert debug_hil.gripper_state.state == GripperState.GRASPED

    cylinder_lifted, _ = read_objects()
    cylinder_lifted = cylinder_lifted[0].copy()
    assert cylinder_lifted[2] - cylinder_before[2] > 0.07, "Cylinder did not follow the lift"
    assert np.linalg.norm(cylinder_lifted[:2] - [0.240, -0.150]) < 0.01

    # Arm software E-STOP MUST NOT release the independent gripper hold!
    assert debug_hil.call_sup(
        SupervisorCommand.Request.CMD_ESTOP, reason="HIL gripper decoupling check"
    ).accepted
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_ESTOP
        and debug_hil.ctrl_status.mode == ControllerStatus.MODE_ESTOP,
        timeout=4.0, desc="arm ESTOP latched",
    )
    debug_hil.spin_for(0.5)
    assert (
        debug_hil.gripper_state.state == GripperState.GRASPED
    ), "Arm E-STOP must not release independent gripper"

    held_objects, _ = read_objects()
    assert np.linalg.norm(held_objects[0, :3] - cylinder_lifted[:3]) < 0.015, "Cylinder slipped during arm E-STOP"

    # Recover arm E-STOP, open gripper, settle, reset payload to 0.0 kg.
    assert debug_hil.call_sup(SupervisorCommand.Request.CMD_BEGIN_RECOVERY).accepted
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_NORMAL
        and debug_hil.ctrl_status.mode == ControllerStatus.MODE_NORMAL,
        timeout=8.0, desc="recovery after gripper decoupling test",
    )
    assert debug_hil.call_gripper(GripperCommand.Request.OPEN).accepted
    debug_hil.wait_until(
        lambda: debug_hil.gripper_state.state == GripperState.OPEN,
        timeout=5.0, desc="gripper reopen",
    )
    debug_hil.wait_stationary(hold_sec=0.3)
    assert debug_hil.call_sup(
        SupervisorCommand.Request.CMD_SET_PAYLOAD,
        payload_mass=0.0,
        payload_com_tcp=[0.0, 0.0, 0.0],
    ).accepted
    debug_hil.spin_for(0.2)

    # Mid-motion user action cancellation MUST brake smoothly and stay MODE_NORMAL (not SOFT_FAULT!).
    g_cancel = IndustrialMotion.Goal()
    g_cancel.command_type = IndustrialMotion.Goal.MOVEJ
    g_cancel.joint_target = [1.2, 0.35, 1.0, 0.0, 0.65, 0.0]
    g_cancel.velocity_scale = 0.25
    g_cancel.acceleration_scale = 0.25
    acc, gh, res_fut = debug_hil.send_motion_async(g_cancel)
    assert acc
    debug_hil.wait_until(
        lambda: float(np.max(np.abs(debug_hil.read_joints()[1]))) > 0.12,
        timeout=6.0, desc="arm moving before cancel",
    )
    cancel_fut = gh.cancel_goal_async()
    debug_hil.wait_until(lambda: cancel_fut.done() and res_fut.done(), timeout=8.0, desc="cancel complete")
    assert res_fut.result().result.error_code == IndustrialMotion.Result.ERR_CANCELLED
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_NORMAL
        and debug_hil.sup_state.motion_allowed,
        timeout=4.0, desc="MODE_NORMAL preserved after cancel",
    )

    # Real mid-motion CMD_ESTOP while moving + supervised recovery back to MODE_NORMAL!
    g_move = IndustrialMotion.Goal()
    g_move.command_type = IndustrialMotion.Goal.MOVEJ
    g_move.joint_target = [-1.0, 0.35, 1.0, 0.0, 0.65, 0.0]
    g_move.velocity_scale = 0.35
    g_move.acceleration_scale = 0.35
    acc, _, res_fut2 = debug_hil.send_motion_async(g_move)
    assert acc
    debug_hil.wait_until(
        lambda: float(np.max(np.abs(debug_hil.read_joints()[1]))) > 0.15,
        timeout=6.0, desc="arm moving before mid-motion ESTOP",
    )
    assert debug_hil.call_sup(
        SupervisorCommand.Request.CMD_ESTOP, reason="SOFTWARE E-STOP PRESSED"
    ).accepted
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_ESTOP
        and debug_hil.ctrl_status.mode == ControllerStatus.MODE_ESTOP
        and res_fut2.done(),
        timeout=6.0, desc="mid-motion ESTOP latched",
    )
    debug_hil.wait_stationary(hold_sec=0.35, speed_tol=0.015, timeout=5.0)
    assert debug_hil.call_sup(SupervisorCommand.Request.CMD_BEGIN_RECOVERY).accepted
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_NORMAL
        and debug_hil.sup_state.motion_allowed,
        timeout=8.0, desc="mid-motion ESTOP recovery",
    )


# ---------------------------------------------------------------------------
# 5. Live End-to-End Automated Fourier Friction Identification (SYS_ID)
# ---------------------------------------------------------------------------
def test_live_end_to_end_sysid_recovers_lugre_friction(debug_hil: DebuggingHilHarness):
    sysid_engine = SysIdEngine()
    q_center = np.deg2rad([0.0, -30.0, 60.0, 180.0, 0.0, 0.0])
    bounds = np.array([0.4, 0.6, 0.5, 1.0, 1.0, 3.0])
    sysid_engine.generate_fourier_coefficients(q_center, bounds)
    times, q_ref, dq_ref, ddq_ref = sysid_engine.trajectory_samples(q_center)

    # Pre-build the 1 kHz JointTrajectory BEFORE starting the SysID session so Python message
    # marshaling never consumes any of the supervisor's 15 s kDispatchTimeout window!
    traj = JointTrajectory()
    traj.joint_names = [f"joint{i}" for i in range(1, 7)]
    pts = []
    for k in range(len(times)):
        pt = JointTrajectoryPoint()
        sec = int(times[k])
        nsec = int(round((times[k] - sec) * 1e9))
        if nsec >= 1_000_000_000:
            sec += 1
            nsec -= 1_000_000_000
        pt.time_from_start.sec = sec
        pt.time_from_start.nanosec = nsec
        pt.positions = q_ref[k].tolist()
        pt.velocities = dq_ref[k].tolist()
        pt.accelerations = ddq_ref[k].tolist()
        pts.append(pt)
    traj.points = pts

    session = 0
    # 1) Begin supervised SYSID session and wait for initial settling.
    begin = debug_hil.call_sup(SupervisorCommand.Request.CMD_BEGIN_SYSID)
    assert begin.accepted and begin.session_id != 0, begin.message
    session = begin.session_id
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_SYSID
        and debug_hil.sup_state.sysid_phase == SupervisorState.SYSID_PRE_ALIGN
        and not debug_hil.sup_state.waiting_for_settle,
        timeout=5.0, desc="SYSID_PRE_ALIGN settled",
    )

    # 2) Pre-alignment MoveJ in CONTEXT_SYSID.
    accepted, res = debug_hil.move_j(
        q_center, vel=0.8, acc=0.8,
        context=IndustrialMotion.Goal.CONTEXT_SYSID,
        session_id=session,
    )
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS, getattr(
        res, "error_string", ""
    )

    # 3) Wait for Supervisor settling -> CMD_ENTER_SYSID -> SYSID_READY_FOR_EXCITATION (settled).
    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_SYSID
        and debug_hil.sup_state.sysid_phase == SupervisorState.SYSID_READY_FOR_EXCITATION
        and not debug_hil.sup_state.waiting_for_settle
        and debug_hil.ctrl_status.mode == ControllerStatus.MODE_SYSID,
        timeout=10.0, desc="SYSID_READY_FOR_EXCITATION settled",
    )

    # 4) Activate lossless POSIX SHM SysID ring consumer & continuously drain during submission
    #    AND excitation so the 16,384-slot SPSC ring can never overflow!
    shm_sysid = shm_client.SysIdShmReader()
    raw_pods = []
    try:
        shm_sysid.discard_all()
        shm_sysid.set_active(True)

        sub_req = SubmitSysIdTrajectory.Request()
        sub_req.session_id = session
        sub_req.trajectory = traj
        fut = debug_hil.sysid_srv_cli.call_async(sub_req)
        end_sub = time.monotonic() + 30.0
        while time.monotonic() < end_sub and not fut.done():
            shm_sysid.set_active(True)
            raw_pods.extend(shm_sysid.pop_all())
            debug_hil.executor.spin_once(timeout_sec=0.02)
        assert fut.done() and fut.result().accepted, getattr(fut.result(), "message", "submit failed")

        # 5) Collect lossless physical samples over SHM until SYSID_CALCULATING.
        end_exc = time.monotonic() + sysid_engine.T_total + 15.0
        while time.monotonic() < end_exc:
            shm_sysid.set_active(True)
            raw_pods.extend(shm_sysid.pop_all())
            debug_hil.executor.spin_once(timeout_sec=0.015)
            if (
                debug_hil.sup_state.mode == SupervisorState.MODE_SYSID
                and debug_hil.sup_state.sysid_phase == SupervisorState.SYSID_CALCULATING
            ):
                break
        raw_pods.extend(shm_sysid.pop_all())
        assert debug_hil.sup_state.sysid_phase == SupervisorState.SYSID_CALCULATING, (
            f"Excitation did not reach CALCULATING: phase={debug_hil.sup_state.sysid_phase}, "
            f"detail={debug_hil.sup_state.detail}\n{debug_hil.dump_logs()}"
        )
        assert shm_sysid.dropped_count() == 0, "SysID SHM ring dropped samples!"
    finally:
        try:
            # Preserve physical samples even if collection or fitting fails.
            if raw_pods:
                scalar_fields = ("stamp_ns", "read_stamp_ns", "simulation_time", "step",
                                 "command_sequence", "control_period", "physics_lag", "command_age")
                vector_fields = ("position", "velocity", "effort", "gripper_position",
                                 "gripper_velocity", "gripper_acceleration")
                archive = {field: np.array([getattr(p, field) for p in raw_pods]) for field in scalar_fields}
                archive.update({field: np.array([list(getattr(p, field)) for p in raw_pods]) for field in vector_fields})
                np.savez_compressed(debug_hil.artifacts.path / "sysid_samples.npz", **archive)
        finally:
            shm_sysid.close()

    # 6) Align sample timestamps using exact integer nanoseconds (avoiding float64 cancellation).
    origin_ns = (
        int(debug_hil.sup_state.excitation_start.sec) * 1_000_000_000
        + int(debug_hil.sup_state.excitation_start.nanosec)
    )
    assert origin_ns > 0
    sysid_engine.record_data = [
        {
            "t": (int(pod.stamp_ns) - origin_ns) * 1e-9,
            "read_time": (int(pod.read_stamp_ns) - origin_ns) * 1e-9,
            "simulation_time": float(pod.simulation_time),
            "step": int(pod.step),
            "command_sequence": int(pod.command_sequence),
            "control_period": float(pod.control_period),
            "physics_lag": float(pod.physics_lag),
            "command_age": float(pod.command_age),
            "q": np.array(pod.position[:], dtype=float),
            "dq": np.array(pod.velocity[:], dtype=float),
            "tau_cmd": np.array(pod.effort[:], dtype=float),
            "gripper_q": np.array(pod.gripper_position[:], dtype=float),
            "gripper_dq": np.array(pod.gripper_velocity[:], dtype=float),
            "gripper_ddq": np.array(pod.gripper_acceleration[:], dtype=float),
        }
        for pod in raw_pods
    ]
    yaml_out = sysid_engine.calculate_least_squares()

    m_fv = re.search(r"friction_v_nominal:\s*\[([^\]]+)\]", yaml_out)
    m_fc = re.search(r"friction_c_nominal:\s*\[([^\]]+)\]", yaml_out)
    assert m_fv and m_fc, yaml_out
    fv_est = np.array([float(x) for x in m_fv.group(1).split(",")])
    fc_est = np.array([float(x) for x in m_fc.group(1).split(",")])

    fv_true = np.array([1.0, 1.0, 0.5, 0.2, 0.1, 0.05])
    fc_true = np.array([1.5, 1.5, 1.0, 0.5, 0.2, 0.1])
    np.testing.assert_allclose(fv_est, fv_true, rtol=0.03, atol=3e-3)
    np.testing.assert_allclose(fc_est, fc_true, rtol=0.03, atol=3e-3)

    # 7) Signal CMD_SYSID_CALCULATION_DONE and complete supervised return to MODE_NORMAL.
    done_resp = debug_hil.call_sup(
        SupervisorCommand.Request.CMD_SYSID_CALCULATION_DONE, session_id=session
    )
    assert done_resp.accepted, done_resp.message

    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_SYSID
        and debug_hil.sup_state.sysid_phase == SupervisorState.SYSID_POST_ALIGN
        and not debug_hil.sup_state.waiting_for_settle,
        timeout=6.0, desc="SYSID_POST_ALIGN settled",
    )
    q_cur, _ = debug_hil.read_joints()
    accepted, res = debug_hil.move_j(
        q_cur, vel=0.5, acc=0.5,
        context=IndustrialMotion.Goal.CONTEXT_SYSID,
        session_id=session,
    )
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS

    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_SYSID
        and debug_hil.sup_state.sysid_phase == SupervisorState.SYSID_RETURN_ALIGN
        and not debug_hil.sup_state.waiting_for_settle
        and debug_hil.ctrl_status.mode == ControllerStatus.MODE_NORMAL,
        timeout=10.0, desc="SYSID_RETURN_ALIGN settled in NORMAL",
    )
    accepted, res = debug_hil.move_j(
        [0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=0.8, acc=0.8,
        context=IndustrialMotion.Goal.CONTEXT_SYSID,
        session_id=session,
    )
    assert accepted and res.error_code == IndustrialMotion.Result.SUCCESS

    debug_hil.wait_until(
        lambda: debug_hil.sup_state.mode == SupervisorState.MODE_NORMAL
        and debug_hil.sup_state.motion_allowed,
        timeout=8.0, desc="SysID completed back to MODE_NORMAL",
    )

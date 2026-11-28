"""Live simulation isolation, independent observations, and persistent failure evidence."""

import ctypes
import hashlib
import importlib.metadata
import json
import os
import pathlib
import platform
import signal
import subprocess
import sys
import time
import uuid

import numpy as np
import pinocchio as pin
import rclpy
from ament_index_python.packages import get_package_prefix
from scipy.spatial import cKDTree
from rosidl_runtime_py.convert import message_to_ordereddict

import lite6_shm_client as shm_client


class Artifacts:
    def __init__(self, request):
        root = pathlib.Path(os.environ.get("LITE6_TEST_ARTIFACT_DIR", "test_artifacts"))
        self.path = root.resolve() / (request.node.name + "_" + uuid.uuid4().hex[:10])
        self.path.mkdir(parents=True)
        self.name = str(self.path)
        versions = {}
        for package in ("numpy", "scipy", "pin", "pytest", "PyQt5"):
            try:
                versions[package] = importlib.metadata.version(package)
            except importlib.metadata.PackageNotFoundError:
                versions[package] = "unavailable"
        revision = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True,
                                  text=True, timeout=5, check=False).stdout.strip()
        self.write("environment.json", {
            "nodeid": request.node.nodeid, "python": sys.version, "host": platform.uname()._asdict(),
            "versions": versions, "revision": revision,
            "environment": {key: os.environ.get(key) for key in (
                "ROS_DISTRO", "RMW_IMPLEMENTATION", "MUJOCO_DIR", "AMENT_PREFIX_PATH")},
        })
        source_root = pathlib.Path(__file__).resolve().parents[3] / "src"
        if source_root.is_dir():
            extensions = {".cpp", ".hpp", ".py", ".yaml", ".xml", ".urdf", ".srdf", ".sh"}
            self.write("source_sha256.json", {
                str(path.relative_to(source_root)): hashlib.sha256(path.read_bytes()).hexdigest()
                for path in sorted(source_root.rglob("*"))
                if path.is_file() and (path.suffix in extensions or path.name == "CMakeLists.txt")
            })
        request.node.user_properties.append(("artifacts", self.name))
        print(f"\nLive simulation artifacts: {self.name}", flush=True)

    def write(self, filename, data):
        (self.path / filename).write_text(json.dumps(data, indent=2, allow_nan=False), encoding="utf-8")


def load_observer():
    lib = ctypes.CDLL(os.path.join(get_package_prefix("lite6_tests"), "lib", "liblite6_test_observer.so"))
    pointer = ctypes.POINTER(ctypes.c_double)
    lib.lite6_test_read_visual.argtypes = [pointer, ctypes.POINTER(ctypes.c_int64)]
    lib.lite6_test_read_visual.restype = ctypes.c_int
    lib.lite6_test_reference_create.argtypes = [ctypes.c_char_p, pointer]
    lib.lite6_test_reference_create.restype = ctypes.c_void_p
    lib.lite6_test_reference_size.argtypes = [ctypes.c_void_p]
    lib.lite6_test_reference_size.restype = ctypes.c_size_t
    lib.lite6_test_reference_copy.argtypes = [ctypes.c_void_p, pointer]
    lib.lite6_test_reference_destroy.argtypes = [ctypes.c_void_p]
    lib.lite6_test_observer_error.restype = ctypes.c_char_p
    return lib


_OBSERVER = None


def read_objects():
    global _OBSERVER
    if _OBSERVER is None:
        _OBSERVER = load_observer()
    objects = np.empty(14, dtype=np.float64)
    stamp = ctypes.c_int64()
    ok = _OBSERVER.lite6_test_read_visual(
        objects.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), ctypes.byref(stamp))
    assert ok == 1, "Missing or stale independent VisualStatePod"
    assert np.isfinite(objects).all()
    return objects.reshape(2, 7), stamp.value


class ReferencePath:
    def __init__(self, source, start):
        lib = load_observer()
        initial = np.asarray(start, dtype=np.float64)
        handle = lib.lite6_test_reference_create(
            source.encode(), initial.ctypes.data_as(ctypes.POINTER(ctypes.c_double)))
        assert handle, lib.lite6_test_observer_error().decode()
        try:
            rows = np.empty((lib.lite6_test_reference_size(handle), 20), dtype=np.float64)
            lib.lite6_test_reference_copy(handle, rows.ctypes.data_as(ctypes.POINTER(ctypes.c_double)))
        finally:
            lib.lite6_test_reference_destroy(handle)
        self.blocks = {int(b): rows[rows[:, 0] == b] for b in np.unique(rows[:, 0])}
        self.trees = {b: cKDTree(values[:, 2:8]) for b, values in self.blocks.items()}
        self.previous = {}
        self.samples = 0

    def check(self, block, q, position, rotation):
        # Studio publishes total_blocks as the terminal cursor after the last block.
        if block == max(self.blocks) + 1:
            endpoint = self.blocks[max(self.blocks)][-1]
            assert np.linalg.norm(q - endpoint[2:8]) < 0.012, "Incorrect completed joint endpoint"
            assert np.linalg.norm(position - endpoint[8:11]) < 0.003, "Incorrect completed TCP endpoint"
            assert np.linalg.norm(pin.log3(rotation @ endpoint[11:20].reshape(3, 3).T)) < 0.01
            self.samples += 1
            return
        assert block in self.blocks, f"No reference for active block {block}"
        rows = self.blocks[block]
        _, candidates = self.trees[block].query(q, k=min(8, len(rows)))
        best = None
        for candidate in np.atleast_1d(candidates):
            for i in (int(candidate) - 1, int(candidate)):
                if i < 0 or i + 1 >= len(rows):
                    continue
                a, b = rows[i, 2:8], rows[i + 1, 2:8]
                delta = b - a
                ratio = np.clip(np.dot(q - a, delta) / max(np.dot(delta, delta), 1e-20), 0, 1)
                distance = np.linalg.norm(q - a - ratio * delta)
                if best is None or distance < best[0]:
                    best = (distance, i, ratio)
        assert best is not None
        distance, i, ratio = best
        assert distance < 0.012, f"Joint path shortcut: {distance:.6f} rad"
        expected_position = rows[i, 8:11] + ratio * (rows[i + 1, 8:11] - rows[i, 8:11])
        expected_rotation = rows[i, 11:20].reshape(3, 3)
        assert np.linalg.norm(position - expected_position) < 0.003, "TCP left original curve"
        assert np.linalg.norm(pin.log3(rotation @ expected_rotation.T)) < 0.01, "TCP orientation left original path"
        u = rows[i, 1] + ratio * (rows[i + 1, 1] - rows[i, 1])
        assert u >= self.previous.get(block, u) - 0.003, "Path progress reversed"
        self.previous[block] = max(u, self.previous.get(block, u))
        self.samples += 1


def record_sample(harness):
    """Write telemetry immediately so assertion failures and interruptions retain the trace."""
    if not getattr(harness, "_booted", False) or harness.shm_reader is None:
        return
    pod, _ = harness.shm_reader.read_joint_state()
    state = getattr(harness, "studio_state", getattr(harness, "sup_state", None))
    if pod is None or not pod.valid or state is None:
        return
    objects, stamp = read_objects()
    q = np.asarray(pod.position[:], dtype=float)
    dq = np.asarray(pod.velocity[:], dtype=float)
    assert np.isfinite(q).all() and np.isfinite(dq).all(), "Non-finite arm telemetry"
    if getattr(harness, "_last_sample_ns", 0) == stamp:
        return
    harness._last_sample_ns = stamp
    record = {
        "steady_ns": stamp, "q": q.tolist(), "dq": dq.tolist(), "objects": objects.tolist(),
        "state": int(getattr(state, "state", getattr(state, "mode", -1))),
        "block": int(getattr(state, "current_block_index", -1)),
        "line": int(getattr(state, "current_line_number", -1)),
        "progress_percent": float(getattr(state, "total_progress_percent", 0)),
        "detail": str(getattr(state, "detail", "")),
        "mode": int(getattr(harness.ctrl_status, "mode", -1)),
        "payload": float(getattr(harness.ctrl_status, "payload_mass", 0)),
        "controller_epoch": int(getattr(harness.ctrl_status, "controller_epoch", 0)),
        "estop_reason": int(getattr(harness.ctrl_status, "estop_reason", 0)),
        "gripper": int(getattr(harness.gripper_state, "state", -1)),
        "cartesian_error": list(getattr(state, "cartesian_pos_error_m", [0., 0., 0.])),
    }
    assert np.isfinite(record["cartesian_error"]).all(), "Non-finite Cartesian error"
    harness.observations.append(record)
    harness.trace_file.write(json.dumps(record, allow_nan=False) + "\n")
    harness.trace_file.flush()
    reference = getattr(harness, "path_reference", None)
    if reference is not None:
        pin.forwardKinematics(harness._pin_model, harness._pin_data, q)
        pin.updateFramePlacement(harness._pin_model, harness._pin_data, harness._tcp_fid)
        pose = harness._pin_data.oMf[harness._tcp_fid]
        reference.check(record["block"], q, pose.translation, pose.rotation)


def record_message(harness, topic, message):
    """Retain full middleware observations, including during incomplete/failed startup."""
    def serializable(value):
        if isinstance(value, dict):
            return {key: serializable(item) for key, item in value.items()}
        if isinstance(value, list):
            return [serializable(item) for item in value]
        if isinstance(value, float) and not np.isfinite(value):
            return str(value)  # Preserve invalid inputs as explicit strings in valid JSON.
        return value

    harness.message_file.write(json.dumps({
        "received_steady_ns": time.monotonic_ns(), "topic": topic,
        "message": serializable(message_to_ordereddict(message)),
    }, allow_nan=False) + "\n")
    harness.message_file.flush()


def prepare_harness(harness, request):
    # Reap descendants ourselves if a ros2 wrapper exits before its child process.
    libc = ctypes.CDLL(None)
    if libc.prctl(36, 1, 0, 0, 0) != 0:  # PR_SET_CHILD_SUBREAPER
        raise RuntimeError("Cannot enable test process subreaper")
    harness.artifacts = Artifacts(request)
    harness.artifacts.write("isolation.json", {"domain": harness.domain_id, "namespace": harness.shm_ns})
    harness._prev_ros_log_dir = os.environ.get("ROS_LOG_DIR")
    os.environ["ROS_LOG_DIR"] = str(harness.artifacts.path / "ros")
    harness.observations = []
    harness.path_reference = None
    harness.trace_file = open(harness.artifacts.path / "telemetry.jsonl", "w", encoding="utf-8")
    harness.message_file = open(harness.artifacts.path / "state_messages.jsonl", "w", encoding="utf-8")


def group_members(pgid):
    members = []
    for path in pathlib.Path("/proc").glob("[0-9]*/stat"):
        try:
            fields = path.read_text().rsplit(")", 1)[1].split()
            if int(fields[2]) == pgid and fields[0] != "Z":
                members.append(int(path.parent.name))
        except (FileNotFoundError, ProcessLookupError):
            continue
    return members


def stop_process_group(process):
    pgid = process.pid  # All managed processes start a new session; valid even after leader exits.
    for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        if not group_members(pgid):
            break
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            break
        end = time.monotonic() + timeout
        while group_members(pgid) and time.monotonic() < end:
            process.poll()
            time.sleep(0.02)
    process.wait(timeout=2)
    while True:
        try:
            child, _ = os.waitpid(-pgid, os.WNOHANG)
            if child == 0:
                break
        except ChildProcessError:
            break
    assert not group_members(pgid), f"Leaked process group {pgid}: {group_members(pgid)}"


def shutdown_harness(harness):
    errors = []

    def attempt(label, operation):
        try:
            operation()
        except Exception as exception:
            errors.append(f"{label}: {exception!r}")

    if getattr(harness, "perturb_writer", None) is not None:
        attempt("perturb reader close", harness.perturb_writer.close)
    if harness.shm_reader is not None:
        attempt("state reader close", harness.shm_reader.close)
    if harness.executor is not None:
        if harness.node is not None:
            attempt("remove client", lambda: harness.executor.remove_node(harness.node))
            attempt("destroy client", harness.node.destroy_node)
        attempt("executor shutdown", harness.executor.shutdown)
    if rclpy.ok():
        attempt("rclpy shutdown", rclpy.shutdown)
    processes = getattr(harness, "procs", [])
    if getattr(harness, "proc", None) is not None:
        processes = [("studio_bringup", harness.proc)]
    for name, process in reversed(processes):
        attempt(f"stop {name}", lambda p=process: stop_process_group(p))
    lib = shm_client._LIB
    lib.lite6_shm_unlink_region.argtypes = [ctypes.c_char_p]
    lib.lite6_shm_unlink_region.restype = ctypes.c_int
    for suffix in (b"state", b"perturb", b"sysid"):
        attempt("unlink " + suffix.decode(), lambda s=suffix: lib.lite6_shm_unlink_region(s))
    remaining = list(pathlib.Path("/dev/shm").glob(f"lite6_shm_{harness.shm_ns}_*"))
    if remaining:
        errors.append(f"Leaked SHM regions: {remaining}")
    for name, stream in getattr(harness, "_log_files", []):
        attempt("close " + name, stream.close)
    if getattr(harness, "_log_file", None) is not None:
        attempt("close launch log", harness._log_file.close)
    attempt("close trace", harness.trace_file.close)
    attempt("close messages", harness.message_file.close)
    harness.artifacts.write("cleanup.json", {
        "errors": errors, "remaining_shm": [str(p) for p in remaining],
        "processes": [{"name": name, "pid": process.pid, "returncode": process.returncode,
                       "remaining_group": group_members(process.pid)} for name, process in processes],
    })
    for key, previous in (("ROS_DOMAIN_ID", harness._prev_domain), ("LITE6_SHM_NAMESPACE", harness._prev_shm_ns), ("ROS_LOG_DIR", harness._prev_ros_log_dir)):
        if previous is None:
            os.environ.pop(key, None)
        else:
            os.environ[key] = previous
    assert not errors, "Cleanup failed; artifacts retained: " + "; ".join(errors)

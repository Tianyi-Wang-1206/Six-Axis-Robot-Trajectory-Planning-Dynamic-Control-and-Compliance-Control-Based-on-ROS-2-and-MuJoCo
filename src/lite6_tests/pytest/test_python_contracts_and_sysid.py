"""Tier-2 Python V&V suite: C++/Python contract parity, SHM ABI, TeachingRecording,
synthetic closed-loop LuGre SysIdEngine identification, preset/scene consistency, and the
visual mesh and cast-shadow assets of the MuJoCo scene.
"""

import ctypes
import json
import math
import os
import pathlib
import re
import struct
import types
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import pytest
from ament_index_python.packages import get_package_share_directory

import lite6_motion_contract as py_contract
import lite6_shm_client as shm_client
from lite6_hmi.sysid_engine import SysIdEngine
from lite6_hmi.teaching_recording import TeachingRecording
from lite6_studio_hmi.dsl_examples import PRESET_PROGRAMS

pytestmark = pytest.mark.unit

_SHM_COUNTER = 0


def _camel_to_screaming_snake(name: str) -> str:
    """Convert C++ kFooBarBaz to Python FOO_BAR_BAZ."""
    stem = name[1:] if name.startswith("k") else name
    s1 = re.sub(r"(.)([A-Z][a-z]+)", r"\1_\2", stem)
    return re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", s1).upper()


# ---------------------------------------------------------------------------
# 1. C++ <-> Python Motion Contract Auto-Discovered Exhaustive Parity Audit
# ---------------------------------------------------------------------------
def test_cpp_python_motion_contract_exact_parity():
    """Every numeric constant in motion_contract.hpp must match lite6_motion_contract.py."""
    ws_root = pathlib.Path(__file__).resolve().parents[3]
    hpp_candidates = [
        ws_root / "src" / "lite6_interfaces" / "include" / "lite6_interfaces" / "motion_contract.hpp",
        pathlib.Path(get_package_share_directory("lite6_interfaces")).parents[1]
        / "include"
        / "lite6_interfaces"
        / "lite6_interfaces"
        / "motion_contract.hpp",
    ]
    hpp_path = next((p for p in hpp_candidates if p.is_file()), None)
    assert hpp_path is not None, f"Could not locate motion_contract.hpp in {hpp_candidates}"
    text = hpp_path.read_text(encoding="utf-8")

    # Auto-discover ALL inline constexpr k* constants in motion_contract.hpp so new additions
    # cannot silently drift between C++ and Python!
    matches = re.findall(
        r"inline\s+constexpr\s+(?:double|int64_t)\s+(k[A-Za-z0-9_]+)\s*=\s*([0-9eE.+\-']+)(?:LL)?\s*;",
        text,
    )
    assert len(matches) >= 35, f"Expected >= 35 contract constants, parsed {len(matches)}"

    cpp_vals = {name: float(raw.replace("'", "")) for name, raw in matches}
    checked_py_names = set()

    for cpp_name, cpp_val in cpp_vals.items():
        if cpp_name.endswith("Ns"):
            sec_name = cpp_name[:-2] + "Sec"
            assert sec_name in cpp_vals, f"No matching *Sec constant for {cpp_name}"
            assert cpp_val == pytest.approx(round(cpp_vals[sec_name] * 1e9), rel=0.0, abs=1.0)
            continue

        py_name = _camel_to_screaming_snake(cpp_name)
        assert hasattr(py_contract, py_name), (
            f"Missing Python constant {py_name} for C++ {cpp_name}"
        )
        py_val = float(getattr(py_contract, py_name))
        assert py_val == pytest.approx(cpp_val, rel=0.0, abs=1e-12), (
            f"Contract mismatch: {cpp_name}={cpp_val} vs {py_name}={py_val}"
        )
        checked_py_names.add(py_name)

    # Also ensure lite6_motion_contract.py does not define extra numeric constants absent from C++.
    py_exported = {
        k
        for k, v in vars(py_contract).items()
        if k.isupper() and isinstance(v, (int, float))
    }
    extra_py = py_exported - checked_py_names
    assert not extra_py, f"Python contract has extra constants not in C++ header: {extra_py}"


# ---------------------------------------------------------------------------
# 2. Python ctypes SHM Bridge ABI, Exact Field Offsets, Clock & Corruption Guard
# ---------------------------------------------------------------------------
def test_python_shm_bridge_abi_and_freshness(monkeypatch):
    global _SHM_COUNTER
    _SHM_COUNTER += 1
    ns = f"pytest_shm_{os.getpid()}_{_SHM_COUNTER}"
    monkeypatch.setenv("LITE6_SHM_NAMESPACE", ns)
    lib = shm_client._LIB
    lib.lite6_shm_unlink_region.argtypes = [ctypes.c_char_p]
    lib.lite6_shm_unlink_region.restype = ctypes.c_int

    def _unlink_all():
        for region in (b"state", b"perturb", b"sysid"):
            lib.lite6_shm_unlink_region(region)

    try:
        _unlink_all()

        # Verify exact POD sizes AND exact ctypes field byte offsets matching C++ ABI.
        assert ctypes.sizeof(shm_client.JointStatePod) == lib.lite6_shm_joint_pod_size()
        assert ctypes.sizeof(shm_client.SysIdSamplePod) == lib.lite6_shm_sysid_pod_size()

        expected_joint_offsets = {
            "position": 0,
            "velocity": 48,
            "effort": 96,
            "gripper_position": 144,
            "gripper_velocity": 160,
            "ros_stamp_ns": 176,
            "steady_stamp_ns": 184,
            "sequence": 192,
            "valid": 200,
        }
        for field_name, offset in expected_joint_offsets.items():
            assert getattr(shm_client.JointStatePod, field_name).offset == offset

        expected_sysid_offsets = {
            "stamp_ns": 0,
            "read_stamp_ns": 8,
            "simulation_time": 16,
            "step": 24,
            "command_sequence": 32,
            "control_period": 40,
            "physics_lag": 48,
            "command_age": 56,
            "position": 64,
            "velocity": 112,
            "effort": 160,
            "gripper_position": 208,
            "gripper_velocity": 224,
            "gripper_acceleration": 240,
        }
        for field_name, offset in expected_sysid_offsets.items():
            assert getattr(shm_client.SysIdSamplePod, field_name).offset == offset

        # Clock & freshness boundary checks.
        now = shm_client.steady_now_ns()
        assert now > 0
        assert shm_client.is_stamp_fresh(now, now, 100_000_000)
        assert shm_client.is_stamp_fresh(now - 100_000_000, now, 100_000_000)
        assert not shm_client.is_stamp_fresh(now - 100_000_001, now, 100_000_000)
        assert not shm_client.is_stamp_fresh(now + 1, now, 100_000_000)
        assert not shm_client.is_stamp_fresh(0, now, 100_000_000)
        assert not shm_client.is_stamp_fresh(-100, now, 100_000_000)

        # Read-only StateShmReader returns (None, 0) cleanly when producer is absent.
        reader = shm_client.StateShmReader()
        pod, seq = reader.read_joint_state()
        assert pod is None and seq == 0
        reader.close()

        # Incompatible / corrupt state SHM file must raise RuntimeError (SHM_OPEN_INCOMPATIBLE).
        euid = os.geteuid()
        corrupt_state = pathlib.Path(f"/dev/shm/lite6_shm_{ns}_state_v1_{euid}")
        corrupt_state.write_bytes(struct.pack("<IIQII", 0xDEADBEEF, 1, 64, 2, 0) + b"\x00" * 40)
        with pytest.raises(RuntimeError, match="Incompatible"):
            shm_client.StateShmReader()
        lib.lite6_shm_unlink_region(b"state")

        # SysIdShmReader creates/opens writable sysid ring cleanly and drains empty.
        sysid_reader = shm_client.SysIdShmReader(batch_size=8)
        sysid_reader.set_active(True)
        sysid_reader.discard_all()
        assert sysid_reader.pop_all() == []
        assert sysid_reader.dropped_count() == 0
        sysid_reader.set_active(False)
        sysid_reader.close()

        # Corrupt sysid SHM segment must raise RuntimeError (SHM_OPEN_INCOMPATIBLE).
        lib.lite6_shm_unlink_region(b"sysid")
        corrupt_sysid = pathlib.Path(f"/dev/shm/lite6_shm_{ns}_sysid_v1_{euid}")
        corrupt_sysid.write_bytes(struct.pack("<IIQII", 0xCAFEBABE, 1, 64, 2, 0) + b"\x00" * 40)
        with pytest.raises(RuntimeError, match="Incompatible"):
            shm_client.SysIdShmReader()

        # Exercise the public reader against native-style buffer writes: returned snapshots
        # must survive subsequent reads and caller mutation without aliasing another result.
        counter = 0

        def write_next_state(handle, pod_pointer, sequence_pointer):
            nonlocal counter
            counter += 1
            pod = ctypes.cast(pod_pointer, ctypes.POINTER(shm_client.JointStatePod)).contents
            pod.position[0] = float(counter)
            pod.valid = 1
            ctypes.cast(sequence_pointer, ctypes.POINTER(ctypes.c_uint64)).contents.value = counter
            return 1

        fake_bridge = types.SimpleNamespace(
            lite6_shm_read_joint_state=write_next_state,
            lite6_shm_state_close=lambda handle: None)
        with monkeypatch.context() as scoped:
            scoped.setattr(shm_client, "_LIB", fake_bridge)
            snapshots = object.__new__(shm_client.StateShmReader)
            snapshots._handle = 1
            snapshots._pod = shm_client.JointStatePod()
            snapshots._seq = ctypes.c_uint64()
            try:
                first, first_seq = snapshots.read_joint_state()
                second, second_seq = snapshots.read_joint_state()
                assert first is not second
                assert (first_seq, second_seq) == (1, 2)
                assert first.position[0] == 1.0 and second.position[0] == 2.0
                first.position[0] = 99.0
                third, third_seq = snapshots.read_joint_state()
                assert third_seq == 3 and third.position[0] == 3.0
                assert first.position[0] == 99.0 and second.position[0] == 2.0
            finally:
                snapshots.close()
    finally:
        _unlink_all()


# ---------------------------------------------------------------------------
# 3. TeachingRecording State Machine, Exact Boundaries & Deep-Copy Isolation
# ---------------------------------------------------------------------------
def test_teaching_recording_edge_cases_and_schema():
    rec = TeachingRecording()
    q = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]

    # Inactive recording ignores samples.
    rec.observe(1.0, q)
    assert len(rec.samples) == 0

    # Exact 10 ms throttle boundary and exact 0.25 s gap boundary.
    rec.start()
    rec.observe(10.000, q)
    rec.observe(10.000, q)                          # exact duplicate ignored
    rec.observe(10.0099, q)                         # < 0.01 - 1e-7 throttled
    rec.observe(10.010, [x + 0.01 for x in q])      # accepted at exact 0.01 s
    rec.observe(10.260, [x + 0.02 for x in q])      # accepted at exact 0.25 s gap
    assert len(rec.samples) == 3
    assert rec.samples[0]["time_s"] == pytest.approx(0.0)
    assert rec.samples[1]["time_s"] == pytest.approx(0.010)
    assert rec.samples[2]["time_s"] == pytest.approx(0.260)
    assert rec.active

    # Non-destructive guard prevents overwriting existing samples on restart.
    rec.stop()
    with pytest.raises(ValueError, match="clear"):
        rec.start()

    # Schema verification AND deep-copy isolation of document().
    rec.points.append({"position_rad": list(q)})
    doc = rec.document()
    assert doc["format"] == "lite6_encoder_teaching_v1"
    assert doc["joint_names"] == [f"joint{i}" for i in range(1, 7)]
    assert doc["positions_unit"] == "rad"
    assert doc["requires_retiming_and_validation"] is True
    assert len(doc["samples"]) == 3
    assert len(doc["points"]) == 1
    doc["samples"][0]["position_rad"][0] = 999.0
    doc["points"][0]["position_rad"][0] = -999.0
    assert rec.samples[0]["position_rad"][0] == pytest.approx(0.1)
    assert rec.points[0]["position_rad"][0] == pytest.approx(0.1)

    # Backward clock jump stops recording; idempotent stop() must preserve failure note.
    rec.samples.clear()
    rec.start()
    rec.observe(5.0, q)
    rec.observe(4.99, q)
    assert not rec.active
    assert "backwards" in rec.note.lower()
    err_note = rec.note
    rec.stop()
    assert rec.note == err_note

    # Feedback gap > 0.25 s stops recording.
    rec.samples.clear()
    rec.start()
    rec.observe(5.0, q)
    rec.observe(5.251, q)
    assert not rec.active
    assert "gap" in rec.note.lower()

    # Non-finite stamp (NaN, +Inf) and non-finite q (NaN, -Inf) stop recording.
    for bad_stamp, bad_q in [
        (math.nan, q),
        (math.inf, q),
        (5.0, [math.nan, 0, 0, 0, 0, 0]),
        (5.0, [0, -math.inf, 0, 0, 0, 0]),
    ]:
        rec.samples.clear()
        rec.start()
        rec.observe(bad_stamp, bad_q)
        assert not rec.active
        assert "invalid" in rec.note.lower()

    # Reject malformed widths before accepting an origin or exporting a partial sample.
    for malformed in ([], q[:5], q + [0.7]):
        rec.samples.clear()
        rec.start()
        rec.observe(1.0, malformed)
        assert not rec.active and rec.samples == []
        assert rec.origin is None and rec.last_stamp is None
        assert "invalid" in rec.note.lower()

    # 60,000-sample cap cleanly terminates recording on sample #60000.
    rec.samples.clear()
    rec.start()
    rec.origin = 0.0
    rec.last_stamp = 599.98
    rec.samples = [{"time_s": 0.0, "position_rad": list(q)}] * 59999
    rec.observe(599.99, q)
    assert len(rec.samples) == 60000
    assert not rec.active
    assert "60000" in rec.note


# ---------------------------------------------------------------------------
# 4. Full Synthetic Closed-Loop LuGre SysIdEngine Benchmark & Branch Coverage
# ---------------------------------------------------------------------------
def _step_lugre_vec(v, z, fc, fs, vs, sigma0, sigma1, sigma2, dt):
    """Exact vectorized mirror of lite6_hardware::LuGreFriction::step()."""
    ratio = v / vs
    g = fc + (fs - fc) * np.exp(-ratio * ratio)
    rate = sigma0 * np.abs(v) / g
    z_dot = v - rate * z
    torque = sigma0 * z + sigma1 * z_dot + sigma2 * v
    moving = v != 0.0
    z_next = z.copy()
    z_ss = np.sign(v[moving]) * (g[moving] / sigma0[moving])
    z_next[moving] = z[moving] + (z_ss - z[moving]) * (-np.expm1(-rate[moving] * dt))
    return torque, z_next


def test_sysid_engine_recovers_true_lugre_friction_and_rejects_bad_data(tmp_path):
    engine = SysIdEngine()

    # A) Center & amplitude validation checks.
    with pytest.raises(ValueError, match="six finite"):
        engine.generate_fourier_coefficients(np.zeros(5), np.ones(6))
    with pytest.raises(ValueError, match="six finite"):
        engine.generate_fourier_coefficients(np.zeros(6), np.array([0.1, 0.0, 0.1, 0.1, 0.1, 0.1]))
    with pytest.raises(ValueError, match="six finite"):
        engine.generate_fourier_coefficients(np.array([np.nan, 0, 0, 0, 0, 0]), np.ones(6))
    with pytest.raises(ValueError, match="strictly inside"):
        engine.generate_fourier_coefficients(np.array([0.0, 0.35, 0.0, 0.0, 0.65, 0.0]), np.ones(6))
    with pytest.raises(ValueError, match="collision"):
        engine.generate_fourier_coefficients(
            np.array([0.0, 1.45, 0.2, 0.0, 0.2, 0.0]),
            np.array([0.3, 0.3, 0.3, 0.3, 0.3, 0.3]),
        )

    # B) _path_is_clear subdivision (> 0.04 rad step) detects colliding midpoint!
    # Pick two collision-free poses whose straight joint-space segment passes through colliding q_mid.
    q_safe_a = np.array([0.0, 0.35, 1.0, 0.0, 0.65, 0.0])
    q_col_mid = np.array([0.0, 1.45, 0.2, 0.0, 0.2, 0.0])
    assert not engine._in_collision(q_safe_a)
    assert engine._in_collision(q_col_mid)
    assert not engine._path_is_clear(np.vstack([q_safe_a, q_col_mid]))
    assert engine._path_is_clear(np.vstack([q_safe_a, q_safe_a + np.array([0.3, 0, 0, 0, 0, 0])]))

    # C) Direct _integrate_zoh_torque unit verification across dseq == 0, 1, and > 1.
    dt_seq = np.array([0.001, 0.001, 0.001])
    cmd_seq = np.array([10, 10, 11, 14])  # dseq = [0, 1, 3]
    cmd_age = np.array([0.0, 0.0, 0.0003, 0.0002])
    tau_seq = np.array([
        [1.0] * 6,
        [2.0] * 6,
        [4.0] * 6,
        [8.0] * 6,
    ])
    tau_int = SysIdEngine._integrate_zoh_torque(dt_seq, cmd_seq, cmd_age, tau_seq)
    # Interval 0 (dseq == 0): holds tau_seq[1] = 2.0 over 0.001 -> 0.002.
    np.testing.assert_allclose(tau_int[0], 2.0 * 0.001, atol=1e-12)
    # Interval 1 (dseq == 1): dt_new = 0.0003, dt_old = 0.0007 -> 2.0*0.0007 + 4.0*0.0003 = 0.0026.
    np.testing.assert_allclose(tau_int[1], 2.0 * 0.0007 + 4.0 * 0.0003, atol=1e-12)
    # Interval 2 (dseq == 3 > 1): trapezoidal 0.5*(4.0+8.0)*0.001 = 0.006.
    np.testing.assert_allclose(tau_int[2], 6.0 * 0.001, atol=1e-12)

    # D) Generate valid collision-free Fourier excitation & verify point/vectorized API parity.
    q0 = np.deg2rad([0.0, -30.0, 60.0, 180.0, 0.0, 0.0])
    bounds = np.array([0.4, 0.6, 0.5, 1.0, 1.0, 3.0])
    progress_msgs = []
    engine.generate_identification_trajectory(q0, bounds, progress=progress_msgs.append)
    assert len(progress_msgs) == 1
    times, q_ref, dq_ref, ddq_ref = engine.trajectory_samples(q0)
    assert len(times) > 6000
    assert np.allclose(dq_ref[0], 0.0, atol=1e-9)
    assert np.allclose(dq_ref[-1], 0.0, atol=1e-9)

    for idx in (0, 137, len(times) // 2, len(times) - 1):
        qp, dqp, ddqp = engine.get_trajectory_point(times[idx], q0)
        np.testing.assert_allclose(qp, q_ref[idx], atol=1e-12)
        np.testing.assert_allclose(dqp, dq_ref[idx], atol=1e-12)
        np.testing.assert_allclose(ddqp, ddq_ref[idx], atol=1e-12)

    # E) Full synthetic closed-loop LuGre benchmark WITH moving gripper jaws!
    fc_true = np.array([1.5, 1.5, 1.0, 0.5, 0.2, 0.1])
    fs_true = np.array([1.725, 1.725, 1.15, 0.575, 0.23, 0.115])
    vs_true = np.full(6, 0.02)
    s0_true = np.array([3000.0, 3000.0, 2000.0, 1000.0, 400.0, 200.0])
    s1_true = np.array([0.075, 0.075, 0.05, 0.025, 0.01, 0.005])
    s2_true = np.array([1.0, 1.0, 0.5, 0.2, 0.1, 0.05])

    z = np.zeros(6)
    records = []
    dt_phys = engine.PHYSICS_STEP
    t_offset = 12.345

    for k in range(len(times)):
        sim_t = k * 0.001
        # Include slight smooth sinusoidal jaw motion to verify 8-DOF articulated dynamics!
        g_amp = 0.003
        g_w = 1.5
        g_q = np.array([-0.005 + g_amp * np.sin(g_w * sim_t), 0.005 - g_amp * np.sin(g_w * sim_t)])
        g_v = np.array([g_amp * g_w * np.cos(g_w * sim_t), -g_amp * g_w * np.cos(g_w * sim_t)])
        g_a = np.array([-g_amp * g_w**2 * np.sin(g_w * sim_t), g_amp * g_w**2 * np.sin(g_w * sim_t)])

        tau_f = np.zeros(6)
        for _ in range(10):
            tau_f, z = _step_lugre_vec(
                dq_ref[k], z, fc_true, fs_true, vs_true, s0_true, s1_true, s2_true, dt_phys
            )
        full_q = np.concatenate((q_ref[k], g_q))
        full_v = np.concatenate((dq_ref[k], g_v))
        full_a = np.concatenate((ddq_ref[k], g_a))
        tau_rb = pin.rnea(engine.dynamics_model, engine.dynamics_data, full_q, full_v, full_a)[:6]
        tau_act = tau_rb + engine.ARMATURE * ddq_ref[k] + tau_f

        sample = {
            "t": sim_t,
            "read_time": t_offset + sim_t,
            "simulation_time": t_offset + sim_t,
            "step": int(k * 10),
            "command_sequence": int(k + 1),
            "control_period": 0.001,
            "physics_lag": 0.0001,
            "command_age": 0.0005,
            "q": q_ref[k].copy(),
            "dq": dq_ref[k].copy(),
            "tau_cmd": tau_act.copy(),
            "gripper_q": g_q.copy(),
            "gripper_dq": g_v.copy(),
            "gripper_ddq": g_a.copy(),
        }
        records.append(sample)
        if k > 0 and k % 250 == 0:
            records.append(dict(sample))

    engine.record_data = records
    yaml_out = engine.calculate_least_squares()

    m_fv = re.search(r"friction_v_nominal:\s*\[([^\]]+)\]", yaml_out)
    m_fc = re.search(r"friction_c_nominal:\s*\[([^\]]+)\]", yaml_out)
    assert m_fv and m_fc, f"Unexpected SysID output:\n{yaml_out}"
    fv_est = np.array([float(x) for x in m_fv.group(1).split(",")])
    fc_est = np.array([float(x) for x in m_fc.group(1).split(",")])

    np.testing.assert_allclose(fv_est, s2_true, rtol=0.015, atol=2e-3)
    np.testing.assert_allclose(fc_est, fc_true, rtol=0.015, atol=2e-3)

    # Save pickle-free .npz archive and verify schema-3 metadata.
    npz_path = engine.save_recording(session=99, origin=0.0, directory=tmp_path)
    assert npz_path.is_file()
    with np.load(npz_path, allow_pickle=False) as archive:
        assert "q" in archive and "tau_cmd" in archive and "metadata" in archive
        meta = json.loads(str(archive["metadata"]))
        assert meta["schema"] == 3
        assert meta["session"] == "99"

    # F) Exhaustive bad-data rejection matrix:
    # 1. Fewer than 5 snapshots
    engine.record_data = records[:4]
    with pytest.raises(ValueError, match="Insufficient physical snapshots"):
        engine.calculate_least_squares()

    # 2. Negative timing metric
    neg_timing = [dict(r) for r in records[:50]]
    neg_timing[10]["physics_lag"] = -0.001
    engine.record_data = neg_timing
    with pytest.raises(ValueError, match="Invalid or reset physical snapshot clock"):
        engine.calculate_least_squares()

    # 3. Non-0.1ms simulation_time / step mismatch
    bad_step = [dict(r) for r in records[:50]]
    bad_step[10]["simulation_time"] += 0.0005
    engine.record_data = bad_step
    with pytest.raises(ValueError, match="fixed 0.1 ms step sequence"):
        engine.calculate_least_squares()

    # 4. ROS/physics clock jump (> 5 ms)
    jump_records = [dict(r) for r in records]
    for r in jump_records[len(jump_records) // 2 :]:
        r["t"] += 0.025
    engine.record_data = jump_records
    with pytest.raises(ValueError, match="clock mapping"):
        engine.calculate_least_squares()

    # 5. Incomplete recording window
    engine.record_data = records[: len(records) // 2]
    with pytest.raises(ValueError, match="Incomplete excitation recording"):
        engine.calculate_least_squares()

    # 6. Telemetry gap (> 50 ms)
    engine.record_data = [r for r in records if not (2.0 < r["t"] < 2.2)]
    with pytest.raises(ValueError, match="telemetry gaps"):
        engine.calculate_least_squares()

    # 7. NaN in arm joint positions / gripper feedback
    nan_q = [dict(r) for r in records]
    nan_q[100]["q"] = np.array([np.nan, 0, 0, 0, 0, 0])
    engine.record_data = nan_q
    with pytest.raises(ValueError, match="Invalid friction identification samples"):
        engine.calculate_least_squares()

    nan_g = [dict(r) for r in records]
    nan_g[100]["gripper_q"] = np.array([np.nan, 0.0])
    engine.record_data = nan_g
    with pytest.raises(ValueError, match="gripper dynamics feedback"):
        engine.calculate_least_squares()

    # 8. Stationary data (< 200 settled high-speed samples)
    still = [dict(r) for r in records]
    for r in still:
        r["q"] = q0.copy()
        r["dq"] = np.zeros(6)
    engine.record_data = still
    with pytest.raises(ValueError, match="fewer than 200 settled"):
        engine.calculate_least_squares()

    # 9. Constant non-zero speed -> ill-conditioned design matrix (cond > 1000)
    const_v = [dict(r) for r in records]
    for k_idx, r in enumerate(const_v):
        t_cur = r["t"]
        r["q"] = q0 + 0.5 * t_cur
        r["dq"] = np.full(6, 0.5)
    engine.record_data = const_v
    with pytest.raises(ValueError, match="insufficient velocity variation"):
        engine.calculate_least_squares()


# ---------------------------------------------------------------------------
# 5. Scene XML & Studio Presets Physical Consistency Audit
# ---------------------------------------------------------------------------
def test_scene_xml_and_studio_presets_consistency():
    desc = pathlib.Path(get_package_share_directory("lite6_description"))
    scene_xml = desc / "mujoco" / "scene.xml"
    assert scene_xml.is_file()
    root = ET.parse(scene_xml).getroot()
    bodies = {b.attrib.get("name"): b for b in root.findall(".//body")}
    assert "grasp_cylinder" in bodies
    assert "grasp_box" in bodies

    cyl_pos = [float(x) for x in bodies["grasp_cylinder"].attrib["pos"].split()]
    box_pos = [float(x) for x in bodies["grasp_box"].attrib["pos"].split()]
    assert cyl_pos == pytest.approx([0.24, -0.15, 0.05], abs=1e-4)
    assert box_pos == pytest.approx([0.24, 0.12, 0.04], abs=1e-4)

    cyl_geom = bodies["grasp_cylinder"].find("geom")
    box_geom = bodies["grasp_box"].find("geom")
    assert cyl_geom is not None and box_geom is not None
    assert float(cyl_geom.attrib["mass"]) == pytest.approx(0.30, abs=1e-6)
    assert float(box_geom.attrib["mass"]) == pytest.approx(0.30, abs=1e-6)
    assert [float(x) for x in cyl_geom.attrib["size"].split()] == pytest.approx([0.015, 0.05], abs=1e-5)
    assert [float(x) for x in box_geom.attrib["size"].split()] == pytest.approx([0.02, 0.015, 0.04], abs=1e-5)

    assert len(PRESET_PROGRAMS) == 4
    for title, code in PRESET_PROGRAMS.items():
        assert len(code.strip()) > 100, f"Preset {title} unexpectedly empty"

    # Cross-check Preset 4 manipulation coordinates and payloads against scene.xml!
    preset4_key = "4. Compliant Stack & Side-Grasp Arc (300 g Objects)"
    assert preset4_key in PRESET_PROGRAMS
    p4 = PRESET_PROGRAMS[preset4_key]
    assert "0.240, -0.150, 0.085" in p4
    assert "0.240, 0.120," in p4
    assert "SetPayload(mass=0.30" in p4
    assert "SetPayload(mass=0.60" in p4
    assert "SetPayload(mass=0.0)" in p4


# ---------------------------------------------------------------------------
# 6. Visual Mesh Assets & Cast-Shadow Configuration Audit
# ---------------------------------------------------------------------------
def _read_obj(path):
    """Positions, normals, triangle vertex indices and triangle normal indices of an OBJ."""
    positions, normals, faces, face_normals = [], [], [], []
    for line in path.read_text(encoding="ascii").splitlines():
        if line.startswith("v "):
            positions.append(line.split()[1:4])
        elif line.startswith("vn "):
            normals.append(line.split()[1:4])
        elif line.startswith("f "):
            corners = [corner.split("/") for corner in line.split()[1:]]
            assert len(corners) == 3 and all(len(c) == 3 and c[2] for c in corners), line
            faces.append([int(c[0]) - 1 for c in corners])
            face_normals.append([int(c[2]) - 1 for c in corners])
    return (np.array(positions, dtype=float), np.array(normals, dtype=float),
            np.array(faces), np.array(face_normals))


def _read_stl_positions(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    record = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    return np.frombuffer(data, dtype=record, count=count, offset=84)["v"].reshape(-1, 3)


def _doubled_triangles(points, min_area=1e-8):
    """Triangles (F,3,3) whose centroid lies on another same-facing triangle.

    "On" means within 3 deg and 0.1 mm, the doubled-skin tolerance of
    tools/generate_visual_meshes.py. CAD micro-slivers below `min_area` [m^2] are ignored.
    """
    from scipy.spatial import cKDTree

    edge1, edge2 = points[:, 1] - points[:, 0], points[:, 2] - points[:, 0]
    normal = np.cross(edge1, edge2)
    area = 0.5 * np.linalg.norm(normal, axis=1)
    normal /= 2.0 * area[:, None]
    offset = np.einsum("ij,ij->i", normal, points[:, 0])
    descriptor = np.column_stack([normal / math.sqrt(2.0 * 1.5e-3), offset / 2e-3])
    pairs = cKDTree(descriptor).query_pairs(1.0, output_type="ndarray")
    if len(pairs) == 0:
        return 0
    pairs = np.vstack([pairs, pairs[:, ::-1]])
    pairs = pairs[area[pairs[:, 0]] > min_area]
    centroid = points[pairs[:, 0]].mean(axis=1)
    height = np.einsum("ij,ij->i", centroid - points[pairs[:, 1], 0], normal[pairs[:, 1]])
    pairs, centroid = pairs[np.abs(height) < 1e-4], centroid[np.abs(height) < 1e-4]
    a, v0, v1 = points[pairs[:, 1], 0], edge1[pairs[:, 1]], edge2[pairs[:, 1]]
    w = centroid - a
    d00, d01, d11 = (np.einsum("ij,ij->i", v0, v0), np.einsum("ij,ij->i", v0, v1),
                     np.einsum("ij,ij->i", v1, v1))
    d20, d21 = np.einsum("ij,ij->i", w, v0), np.einsum("ij,ij->i", w, v1)
    denominator = d00 * d11 - d01 * d01
    beta = (d11 * d20 - d01 * d21) / denominator
    gamma = (d00 * d21 - d01 * d20) / denominator
    inside = (beta > 1e-6) & (gamma > 1e-6) & (beta + gamma < 1.0 - 1e-6)
    return len(np.unique(pairs[inside, 0]))


def test_visual_meshes_are_clean_refined_and_smoothly_shaded():
    """Regression for faceted links and the over-bright link4/link5 skins under cast shadows.

    The visual meshes must be the refined OBJs of tools/generate_visual_meshes.py: no repeated
    or doubled (coplanar, same-facing) triangles, which MuJoCo's additive shadow-light pass
    lights twice; per-corner smooth normals instead of one flat normal per triangle; and a
    surface that stays on the source STL shell.
    """
    mujoco_dir = pathlib.Path(get_package_share_directory("lite6_description")) / "mujoco"
    root = ET.parse(mujoco_dir / "lite6.xml").getroot()
    meshdir = mujoco_dir / root.find("compiler").attrib["meshdir"]
    files = {m.attrib.get("name", pathlib.Path(m.attrib["file"]).stem): meshdir / m.attrib["file"]
             for m in root.iter("mesh")}
    visual = [g.attrib["mesh"] for g in root.iter("geom") if g.attrib.get("class") == "visual"]
    assert len(visual) == 10

    for name in visual:
        path = files[name]
        assert path.suffix == ".obj", f"{name}: visual mesh {path.name} is not a generated OBJ"
        assert "tools/generate_visual_meshes.py" in path.read_text(encoding="ascii")[:400], name
        positions, normals, faces, face_normals = _read_obj(path)
        assert np.isfinite(positions).all() and np.isfinite(normals).all(), name
        assert np.allclose(np.linalg.norm(normals, axis=1), 1.0, atol=1e-4), name

        # No repeated triangle, also not through two vertices at the same position.
        position_id = np.unique(np.round(positions / 1e-9).astype(np.int64), axis=0,
                                return_inverse=True)[1].reshape(-1)
        keys = np.sort(position_id[faces], axis=1)
        assert len(np.unique(keys, axis=0)) == len(faces), f"{name}: repeated triangles"
        corners = positions[faces]
        area2 = np.linalg.norm(np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]), axis=1)
        assert area2.min() > 0.0, f"{name}: degenerate triangles"
        assert _doubled_triangles(positions[faces]) == 0, f"{name}: doubled surface triangles"

        # Smooth shading: most triangles interpolate different corner normals.
        smooth = (face_normals[:, 0] != face_normals[:, 1]) | (face_normals[:, 1] != face_normals[:, 2])
        assert smooth.mean() > 0.5, f"{name}: only {smooth.mean():.0%} smoothly shaded triangles"

        # The curved patches refine the source shell; they must not bulge away from it.
        source = _read_stl_positions(path.with_suffix(".stl"))
        assert np.abs(positions.min(axis=0) - source.min(axis=0)).max() < 5e-4, name
        assert np.abs(positions.max(axis=0) - source.max(axis=0)).max() < 5e-4, name


def test_cast_shadow_map_covers_the_workspace_at_fine_resolution():
    """Regression for jagged cast-shadow edges on the robot and the objects on the bench.

    MuJoCo's classic renderer samples the shadow map without filtering, so the texel size on
    the robot sets the stair-step size. The single shadow-casting key light must use a large
    map and a frustum (2 * cutoff * shadowscale, MuJoCo's own orientation) that is tight
    around the bench, its legs, the robot's reach and the window sills.
    """
    scene = ET.parse(pathlib.Path(get_package_share_directory("lite6_description"))
                     / "mujoco" / "scene.xml").getroot()
    size = int(scene.find("visual/quality").attrib["shadowsize"])
    scale = float(scene.find("visual/map").attrib.get("shadowscale", "0.6"))
    lights = [light for light in scene.iter("light") if light.attrib.get("castshadow") == "true"]
    assert len(lights) == 1
    light = lights[0]
    assert light.attrib.get("directional", "false") == "false"
    position = np.array([float(x) for x in light.attrib["pos"].split()])
    forward = np.array([float(x) for x in light.attrib["dir"].split()])
    forward /= np.linalg.norm(forward)
    half_angle = math.radians(float(light.attrib["cutoff"]) * scale)

    # mjr_orthoVec / mjr_lookAt: the square shadow frustum's side and up axes.
    up = np.cross(forward, [-1.0, 0.0, 0.0])
    if up @ up <= 0.01:
        up = np.cross(forward, [0.0, 1.0, 0.0])
    side = np.cross(forward, up / np.linalg.norm(up))
    side /= np.linalg.norm(side)
    up = np.cross(side, forward)

    bench = [[x, y, z] for x in (-0.92, 1.52) for y in (-0.78, 0.78) for z in (0.0, -0.12)]
    legs = [[x, y, -0.8] for x in (-0.80, 1.40) for y in (-0.65, 0.65)]
    reach = [[x, y, z] for x in (-0.5, 0.6) for y in (-0.55, 0.55) for z in (0.0, 0.95)]
    sills = [[x, y, z] for x in (-2.3, -0.3, 0.3, 2.3) for y in (2.70, 2.92) for z in (-0.1, 0.46)]
    rays = np.array(bench + legs + reach + sills) - position
    depth = rays @ forward
    assert (depth > 0).all()
    spread = np.abs(np.column_stack([rays @ side, rays @ up])).max(axis=1) / depth
    assert spread.max() < math.tan(half_angle), "shadow frustum misses part of the scene"

    texel = 2.0 * np.linalg.norm(np.array([0.0, 0.0, 0.3]) - position) * math.tan(half_angle) / size
    assert size >= 8192 and texel < 0.6e-3, f"{texel * 1e3:.2f} mm shadow texels on the robot"

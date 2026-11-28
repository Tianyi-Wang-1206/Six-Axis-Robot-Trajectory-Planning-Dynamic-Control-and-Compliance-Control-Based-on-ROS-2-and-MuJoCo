"""Tier-2 Cross-Config Parity & Headless PyQt5 HMI Test Suite.

Runs completely headlessly under QT_QPA_PLATFORM=offscreen without any live ROS 2
simulation nodes, verifying:
  1. Cross-file physical, kinematic, friction, gripper & controller parameter parity
     across MuJoCo XML, URDFs, YAML configs, C++ headers, and Python modules.
  2. Debugging HMI state-projection (_view_state) & error-code mapping completeness.
  3. Studio HMI CodeEditor, Lite6ScriptHighlighter keyword sync & offscreen painting.
  4. StudioMainWindow enum table completeness, 10-state UI button gating, compile
     reconciliation, and dirty-source run-blocking invariants.
  5. Debugging HMI ComplianceTab gain range parity, mode switching & teaching capture.
  6. StudioRosWorker monotonic epoch/revision filtering, supervisor watchdog, pending
     timeout sweep, and SHM telemetry writer-restart handling.
"""

import json
import math
import os
import pathlib
import re
import threading
import time
import types
import xml.etree.ElementTree as ET

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from PyQt5.QtCore import QObject, pyqtSignal, QLocale
from PyQt5.QtGui import QDoubleValidator
from PyQt5.QtWidgets import QApplication

import lite6_motion_contract as py_contract
import lite6_shm_client as shm_client
from lite6_hmi.compliance_tab import ComplianceTab
from lite6_hmi.gui_main import PyQtHMI
from lite6_hmi.supervisor_worker import Lite6StateMachine, ROS2Worker, _view_state
from lite6_hmi.sysid_engine import SysIdEngine
from lite6_hmi.teaching_recording import TeachingRecording
from lite6_interfaces.action import IndustrialMotion
from lite6_interfaces.msg import (
    CompileDiagnostic,
    ControllerStatus,
    GripperState,
    StudioState,
    SupervisorState,
)
from lite6_interfaces.srv import (
    CompileProgram,
    ControllerCommand,
    StudioCommand,
    SupervisorCommand,
)
from lite6_studio_hmi.code_editor import CodeEditor, Lite6ScriptHighlighter
from lite6_studio_hmi.studio_ros_client import StudioRosWorker
from lite6_studio_hmi.studio_window import (
    StudioMainWindow,
    _CTRL_MODE_NAMES,
    _DIAG_STAGE_NAMES,
    _ESTOP_REASON_NAMES,
    _GRIPPER_STATE_NAMES,
    _STATE_META,
)

pytestmark = [pytest.mark.unit, pytest.mark.hmi]


@pytest.fixture(scope="module")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication(["pytest-lite6-hmi"])
    yield app


# ---------------------------------------------------------------------------
# 1. Cross-File Physical, Kinematic, Friction & Controller Parameter Parity
# ---------------------------------------------------------------------------
def test_cross_config_and_model_parameter_parity():
    ws_root = pathlib.Path(__file__).resolve().parents[3]
    # Package-format 3 requires dependency declarations before the final export element.
    for manifest in (ws_root / "src").glob("*/package.xml"):
        tags = [element.tag for element in ET.parse(manifest).getroot()]
        if "export" in tags:
            assert tags[-1] == "export", f"Elements after export in {manifest}"
    desc = pathlib.Path(get_package_share_directory("lite6_description"))
    hw = pathlib.Path(get_package_share_directory("lite6_hardware"))
    kin = pathlib.Path(get_package_share_directory("lite6_kinematics"))

    # Load MuJoCo lite6.xml
    mj_root = ET.parse(desc / "mujoco" / "lite6.xml").getroot()
    mj_opt = mj_root.find("option")
    assert mj_opt is not None
    assert float(mj_opt.attrib["timestep"]) == pytest.approx(0.0001, abs=1e-12)

    mj_default_joint = mj_root.find(".//default[@class='lite6']/joint")
    assert mj_default_joint is not None
    mj_armature = float(mj_default_joint.attrib["armature"])
    assert mj_armature == pytest.approx(0.1, abs=1e-12)

    mj_joint_ranges = {}
    for j in mj_root.findall(".//worldbody//joint"):
        name = j.attrib.get("name", "")
        if re.fullmatch(r"joint[1-6]", name):
            lo, hi = [float(v) for v in j.attrib["range"].split()]
            mj_joint_ranges[name] = (lo, hi)
    assert len(mj_joint_ranges) == 6

    # Load URDFs (lite6.urdf & lite6_arm.urdf)
    for urdf_name in ("lite6.urdf", "lite6_arm.urdf"):
        u_root = ET.parse(desc / "urdf" / urdf_name).getroot()
        for j in u_root.findall("joint"):
            name = j.attrib.get("name", "")
            if name in mj_joint_ranges:
                lim = j.find("limit")
                assert lim is not None
                lo_u, hi_u = float(lim.attrib["lower"]), float(lim.attrib["upper"])
                assert (lo_u, hi_u) == pytest.approx(mj_joint_ranges[name], abs=1e-4), (
                    f"{urdf_name} {name} limits mismatch MuJoCo XML"
                )

    # Load YAML configs
    kin_cfg = yaml.safe_load((kin / "config" / "kinematic_limits.yaml").read_text(encoding="utf-8"))
    ctrl_cfg = yaml.safe_load((hw / "config" / "ros2_controllers.yaml").read_text(encoding="utf-8"))
    comp_cfg = yaml.safe_load(
        (hw / "config" / "controllers_compliance_mode.yaml").read_text(encoding="utf-8")
    )
    grip_cfg = yaml.safe_load((hw / "config" / "gripper.yaml").read_text(encoding="utf-8"))["gripper"]

    cm_params = ctrl_cfg["controller_manager"]["ros__parameters"]
    ctc_params = ctrl_cfg["ctc_controller"]["ros__parameters"]
    comp_params = comp_cfg["ctc_controller"]["ros__parameters"]

    assert cm_params["update_rate"] == int(py_contract.CONTROL_RATE_HZ)
    assert ctc_params["armature"] == pytest.approx([mj_armature] * 6, abs=1e-12)
    assert ctc_params["tanh_slope"] == pytest.approx(SysIdEngine.TANH_SLOPE, abs=1e-9)
    assert SysIdEngine.ARMATURE == pytest.approx(mj_armature, abs=1e-12)
    assert SysIdEngine.SAMPLE_PERIOD == pytest.approx(py_contract.CONTROL_DT_SEC, abs=1e-12)
    assert SysIdEngine.PHYSICS_STEP == pytest.approx(0.0001, abs=1e-12)

    # Joint limits parity: kinematic_limits.yaml <-> MuJoCo XML <-> ros2_controllers.yaml
    for idx in range(6):
        jname = f"joint{idx + 1}"
        jlim = kin_cfg["joint_limits"][jname]
        assert (jlim["min_pos"], jlim["max_pos"]) == pytest.approx(mj_joint_ranges[jname], abs=1e-4)
        assert ctc_params["execution.max_joint_velocity"][idx] == pytest.approx(jlim["max_vel"], abs=1e-9)
        assert ctc_params["execution.max_joint_acceleration"][idx] == pytest.approx(jlim["max_acc"], abs=1e-9)
        assert ctc_params["execution.goal_velocity_tolerance"][idx] == pytest.approx(
            py_contract.RIGID_GOAL_VELOCITY_TOLERANCE_RAD_PER_SEC, abs=1e-9
        )

    # LuGre C++ header <-> ros2_controllers.yaml nominal friction parity
    lugre_candidates = [
        ws_root / "src" / "lite6_hardware" / "include" / "lite6_hardware" / "lugre_friction.hpp",
        hw.parents[1] / "include" / "lite6_hardware" / "lite6_hardware" / "lugre_friction.hpp",
    ]
    lugre_hpp = next((p for p in lugre_candidates if p.is_file()), None)
    assert lugre_hpp is not None
    lugre_rows = re.findall(
        r'\{"joint([1-6])",\s*\{([0-9.]+),\s*([0-9.]+),\s*([0-9.]+),\s*([0-9.]+),\s*([0-9.]+),\s*([0-9.]+)\}\}',
        lugre_hpp.read_text(encoding="utf-8"),
    )
    assert len(lugre_rows) == 6
    for idx, (jnum, fc, fs, vs, s0, s1, s2) in enumerate(lugre_rows):
        assert int(jnum) == idx + 1
        assert float(fs) == pytest.approx(1.15 * float(fc), rel=1e-6)
        assert ctc_params["friction_c_nominal"][idx] == pytest.approx(float(fc), abs=1e-9)
        assert ctc_params["friction_v_nominal"][idx] == pytest.approx(float(s2), abs=1e-9)

    # Compliance & impedance execution contract consistency
    assert comp_params["compliance"]["characteristic_length"] == pytest.approx(0.25, abs=1e-9)
    for mode_key in ("joint_impedance", "cartesian_impedance", "teach"):
        assert comp_params["compliance"][mode_key]["entry_max_speed"] == pytest.approx(
            py_contract.CONTROLLER_ENTRY_MAX_SPEED_RAD_PER_SEC, abs=1e-9
        )
        assert comp_params["compliance"][mode_key]["max_joint_velocity"] == pytest.approx(3.0, abs=1e-9)
    imp_exec = comp_params["impedance_execution"]
    assert imp_exec["entry_max_speed"] == pytest.approx(
        py_contract.CONTROLLER_ENTRY_MAX_SPEED_RAD_PER_SEC, abs=1e-9
    )
    assert imp_exec["goal_velocity_tolerance"] == pytest.approx(
        py_contract.PLANNER_SETTLE_SPEED_RAD_PER_SEC, abs=1e-9
    )

    # Gripper config invariants matching GripperControl::initialize()
    assert 0.0 < grip_cfg["max_velocity"] <= 0.05
    assert grip_cfg["stationary_velocity"] < grip_cfg["max_velocity"]
    assert 2.0 * grip_cfg["grasp_force"] < grip_cfg["max_force"]
    assert grip_cfg["settle_time"] < grip_cfg["travel_timeout"]
    assert grip_cfg["grasp_confirm_time"] < grip_cfg["travel_timeout"]
    assert 0.0 < grip_cfg["contact_normal_cosine"] <= 1.0


# ---------------------------------------------------------------------------
# 2. Debugging HMI Pure Projection (_view_state) & Error-Code Mapping
# ---------------------------------------------------------------------------
def test_debugging_hmi_view_state_and_error_mapping():
    S = SupervisorState

    def _msg(mode=S.MODE_NORMAL, motion_phase=S.MOTION_IDLE, sysid_phase=S.SYSID_NONE, settle=False):
        m = SupervisorState()
        m.mode = mode
        m.motion_phase = motion_phase
        m.sysid_phase = sysid_phase
        m.waiting_for_settle = settle
        return m

    assert _view_state(_msg(S.MODE_INITIALIZING)) == Lite6StateMachine.INIT
    assert _view_state(_msg(S.MODE_ESTOP)) == Lite6StateMachine.ERROR
    assert _view_state(_msg(S.MODE_FAULT)) == Lite6StateMachine.ERROR
    assert _view_state(_msg(S.MODE_SOFT_FAULT)) == Lite6StateMachine.SOFT_ERROR
    assert _view_state(_msg(S.MODE_RECOVERING)) == Lite6StateMachine.RECOVERING
    assert _view_state(_msg(S.MODE_JOINT_IMPEDANCE)) == "JOINT IMPEDANCE"
    assert _view_state(_msg(S.MODE_CARTESIAN_IMPEDANCE)) == "CARTESIAN IMPEDANCE"
    assert _view_state(_msg(S.MODE_TEACH)) == "DRAG TEACHING"
    assert "SWITCHING" in _view_state(_msg(S.MODE_COMPLIANCE_SWITCHING))

    # Motion phases in MODE_NORMAL
    assert _view_state(_msg(S.MODE_NORMAL, S.MOTION_IDLE)) == Lite6StateMachine.IDLE
    assert _view_state(_msg(S.MODE_NORMAL, S.MOTION_PLANNING)) == Lite6StateMachine.PLANNING
    assert "CTC" in _view_state(_msg(S.MODE_NORMAL, S.MOTION_WAITING_CTC))
    assert _view_state(_msg(S.MODE_NORMAL, S.MOTION_EXECUTING)) == Lite6StateMachine.EXECUTING
    assert "CANCELING" in _view_state(_msg(S.MODE_NORMAL, S.MOTION_CANCELING))

    # All 10 SysID phases + waiting_for_settle override
    assert "SETTLING" in _view_state(_msg(S.MODE_SYSID, sysid_phase=S.SYSID_PRE_ALIGN, settle=True))
    sysid_phases = [
        S.SYSID_PRE_ALIGN,
        S.SYSID_WAIT_CONTROLLER_MODE,
        S.SYSID_READY_FOR_EXCITATION,
        S.SYSID_VALIDATING,
        S.SYSID_EXCITING,
        S.SYSID_CALCULATING,
        S.SYSID_POST_ALIGN,
        S.SYSID_WAIT_NORMAL_MODE,
        S.SYSID_RETURN_ALIGN,
        S.SYSID_COMPLETING,
    ]
    seen_labels = set()
    for p in sysid_phases:
        lbl = _view_state(_msg(S.MODE_SYSID, sysid_phase=p, settle=False))
        assert lbl.startswith("FRICTION ID:")
        seen_labels.add(lbl)
    assert len(seen_labels) == len(sysid_phases)

    # Every IndustrialMotion.Result error code maps to a human-readable string (never "Unknown").
    R = IndustrialMotion.Result
    for attr in dir(R):
        if attr == "SUCCESS" or attr.startswith("ERR_"):
            code = getattr(R, attr)
            label = ROS2Worker.get_planner_error_str(None, code)
            assert not label.startswith("Unknown"), f"Unmapped error code {attr}={code}"
    assert "Unknown ErrorCode (999)" == ROS2Worker.get_planner_error_str(None, 999)

    # A restart heartbeat after the filter-reset threshold but before the watchdog
    # must invalidate an Action whose response was lost with the old planner.
    signal = types.SimpleNamespace(emit=lambda *args: None)
    for gap, epoch in ((0.5, 11), (0.9, 11), (0.9, 2)):
        old = _msg()
        old.planner_epoch, old.revision = 10, 20
        new = _msg()
        new.planner_epoch, new.revision = epoch, 1
        new.motion_allowed, new.controller_fresh = True, True
        worker = types.SimpleNamespace(
            state_lock=threading.RLock(), last_supervisor_rx_time=time.monotonic() - gap,
            _planner_epoch=10, _revision=20, _motion_pending=True, _goal_epoch=3,
            current_goal_handle=object(), _begin_pending=False, _sysid_session=0,
            _recovery_session=0, _phase_actions=set(), supervisor_state=old,
            _sysid_shm_enabled=False, teaching=TeachingRecording(), _last_view=None,
            _manual_estop_active=False, _direct_estop_sent=False, _estop_requested_at=0.0,
            state_signal=signal, estop_fault_signal=signal, _drive_supervisor_phase=lambda msg: None)
        ROS2Worker._supervisor_cb(worker, new)
        assert worker._planner_epoch == epoch
        assert not worker._motion_pending and worker.current_goal_handle is None
        assert worker._goal_epoch == 4
        goal = IndustrialMotion.Goal()
        goal.context = IndustrialMotion.Goal.CONTEXT_NORMAL
        assert ROS2Worker._validate_motion_unlocked(worker, goal) is None
        assert not ROS2Worker.check_watchdog(worker)
        # Late responses from the old incarnation remain invalidated.
        current_goal_epoch = worker._goal_epoch
        worker.last_supervisor_rx_time = time.monotonic()
        ROS2Worker._supervisor_cb(worker, new)
        assert worker._goal_epoch == current_goal_epoch


# ---------------------------------------------------------------------------
# 3. Studio HMI CodeEditor, Highlighter Keyword Sync & Offscreen Rendering
# ---------------------------------------------------------------------------
def test_studio_code_editor_and_highlighter_keyword_sync(qapp):
    editor = CodeEditor()
    editor.resize(640, 320)
    script = (
        "# Sample script\n"
        "joint READY = [0.0, 0.35, 1.0, 0.0, 0.65, 0.0]\n"
        "MoveJ(READY, vel=0.8, acc=0.8)\n"
        "Gripper(action=OPEN, wait=true)\n"
    )
    editor.setPlainText(script)
    assert editor.blockCount() == 5

    # Verify syntax highlighter covers all core DSL commands and parameters.
    rule_patterns = [rx.pattern() for rx, _ in editor._highlighter._rules]
    joined = "\n".join(rule_patterns)
    for kw in (
        "joint", "pose", "MoveJ", "MoveP", "MoveL", "MoveC", "MovePVA",
        "ImpedanceCartesian", "Gripper", "Wait", "SetPayload", "Pose", "point",
        "vel", "acc", "jerk", "blend", "kt", "kr", "dr", "zeta_t", "zeta_r",
        "wrench_ff", "hold", "JOINT", "CARTESIAN", "OPEN", "CLOSE", "STOP", "deg", "rad",
    ):
        assert rf"\b{kw}\b" in joined, f"Keyword {kw!r} missing from Lite6ScriptHighlighter"

    # Clamped jump_to_line checks.
    editor.jump_to_line(-5, -10)
    assert editor.textCursor().blockNumber() == 0
    assert editor.textCursor().columnNumber() == 0

    editor.jump_to_line(3, 7)
    assert editor.textCursor().blockNumber() == 2
    assert editor.textCursor().columnNumber() == 6

    editor.jump_to_line(999, 999)
    assert editor.textCursor().blockNumber() == editor.blockCount() - 1

    # Diagnostic & active-line markers + snippet insertion + offscreen paint smoke test.
    editor.set_diagnostic_markers({2}, {3})
    editor.set_active_line(3)
    assert len(editor.extraSelections()) >= 3

    editor.jump_to_line(1, 1)
    editor.insert_snippet_at_cursor("Wait(0.1)\n")
    assert editor.toPlainText().startswith("Wait(0.1)\n")

    pixmap = editor.grab()
    assert not pixmap.isNull() and pixmap.width() > 0 and pixmap.height() > 0
    editor.close()


# ---------------------------------------------------------------------------
# 4. StudioMainWindow Enum Coverage, 10-State Gating & Compile Reconciliation
# ---------------------------------------------------------------------------
class _StubStudioWorker(QObject):
    studio_state_updated = pyqtSignal(object)
    controller_status_updated = pyqtSignal(object)
    gripper_state_updated = pyqtSignal(object)
    telemetry_updated = pyqtSignal(object, object, object)
    compile_finished = pyqtSignal(object)
    compile_delayed = pyqtSignal(object)
    command_finished = pyqtSignal(int, bool, str)
    gripper_finished = pyqtSignal(int, bool, str)
    supervisor_offline = pyqtSignal(str)
    ros_log = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.commands = []
        self.compiles = []
        self._seq = 0

    def request_compile(self, source_code, use_current_robot_start=True, custom_start=None, auto_load=True):
        self._seq += 1
        self.compiles.append((self._seq, source_code, auto_load))
        return self._seq

    def request_command(self, command_code, reason="", expected_revision=0, expected_planner_epoch=None):
        self.commands.append((command_code, reason, expected_revision, expected_planner_epoch))

    def request_gripper(self, action_code):
        self.commands.append(("gripper", action_code))


def test_studio_window_enum_tables_and_button_gating(qapp):
    # A) Verify every ROS 2 enum constant has a UI display mapping!
    for attr in dir(StudioState):
        if attr.startswith("STATE_"):
            assert getattr(StudioState, attr) in _STATE_META, f"Missing _STATE_META[{attr}]"
    for attr in dir(ControllerStatus):
        if attr.startswith("MODE_"):
            assert getattr(ControllerStatus, attr) in _CTRL_MODE_NAMES, f"Missing _CTRL_MODE_NAMES[{attr}]"
        if attr.startswith("ESTOP_"):
            assert getattr(ControllerStatus, attr) in _ESTOP_REASON_NAMES, f"Missing _ESTOP_REASON_NAMES[{attr}]"
    for attr in dir(GripperState):
        if attr in ("BLOCKED", "STOPPED", "OPENING", "CLOSING", "OPEN", "CLOSED", "GRASPED", "FAULT"):
            assert getattr(GripperState, attr) in _GRIPPER_STATE_NAMES, f"Missing _GRIPPER_STATE_NAMES[{attr}]"
    for attr in dir(CompileDiagnostic):
        if attr.startswith("STAGE_"):
            assert getattr(CompileDiagnostic, attr) in _DIAG_STAGE_NAMES, f"Missing _DIAG_STAGE_NAMES[{attr}]"

    # B) Instantiate StudioMainWindow headlessly with stub worker and audit all 10 states.
    worker = _StubStudioWorker()
    win = StudioMainWindow(worker)

    def _mk_state(state_code, rev=1, prog_id="", prog_rev=0, compile_req_id=0):
        m = StudioState()
        m.planner_epoch = 42
        m.revision = rev
        m.state = state_code
        m.loaded_program_id = prog_id
        m.program_revision = prog_rev
        m.last_compile_request_id = compile_req_id
        m.controller_mode = ControllerStatus.MODE_NORMAL
        m.controller_fresh = True
        m.joint_states_fresh = True
        m.gripper_ready = True
        return m

    # Trigger compile -> receive compile_finished + STATE_COMPILED_READY -> Run enabled!
    win.on_studio_state(_mk_state(StudioState.STATE_IDLE, rev=1))
    assert win.btn_compile.isEnabled()
    assert not win.btn_run_resume.isEnabled()

    win.trigger_compile()
    assert len(worker.compiles) == 1
    req_id, src, _ = worker.compiles[0]
    assert not win.btn_compile.isEnabled()  # compile_in_flight disables re-compile

    resp = CompileProgram.Response()
    resp.success = True
    resp.request_id = req_id
    resp.total_statements = 2
    resp.total_blocks = 2
    resp.estimated_duration_sec = 1.5
    resp.total_samples_1khz = 1500
    win.on_compile_finished(resp)
    win.on_studio_state(_mk_state(StudioState.STATE_COMPILED_READY, rev=2, prog_id="p1", prog_rev=1, compile_req_id=req_id))

    assert win.btn_run_resume.isEnabled()
    assert win.btn_step.isEnabled()
    assert not win.btn_pause.isEnabled()
    assert not win.editor.isReadOnly()

    # Editing source marks dirty and IMMEDIATELY blocks Run/Step until recompiled!
    win.editor.setPlainText(src + "\nWait(0.1)\n")
    assert not win.btn_run_resume.isEnabled()
    assert not win.btn_step.isEnabled()

    # Restore compiled source -> Run re-enables.
    win.editor.setPlainText(src)
    win._mark_source_dirty(False)
    assert win.btn_run_resume.isEnabled()

    # Verify gating across RUNNING, PAUSED, STEPPING, STOPPING, FAULT, ESTOP, RECOVERING.
    win.on_studio_state(_mk_state(StudioState.STATE_RUNNING, rev=3, prog_id="p1", prog_rev=1))
    assert win.editor.isReadOnly()
    assert win.btn_pause.isEnabled() and win.btn_stop.isEnabled()
    assert not win.btn_compile.isEnabled() and not win.btn_run_resume.isEnabled()

    win.on_studio_state(_mk_state(StudioState.STATE_PAUSED, rev=4, prog_id="p1", prog_rev=1))
    assert win.btn_run_resume.text() == "Resume"
    assert win.btn_run_resume.isEnabled() and win.btn_step.isEnabled() and win.btn_stop.isEnabled()

    win.on_studio_state(_mk_state(StudioState.STATE_FAULT, rev=5, prog_id="p1", prog_rev=1))
    assert win.btn_reset_fault.isEnabled() and not win.btn_recover.isEnabled()

    win.on_studio_state(_mk_state(StudioState.STATE_ESTOP, rev=6, prog_id="p1", prog_rev=1))
    assert win.btn_recover.isEnabled() and not win.btn_reset_fault.isEnabled()

    win.on_studio_state(_mk_state(StudioState.STATE_RECOVERING, rev=7, prog_id="p1", prog_rev=1))
    assert win.editor.isReadOnly() and not win.btn_recover.isEnabled()

    # Failed compile populates diagnostic table & highlights error line.
    win.on_studio_state(_mk_state(StudioState.STATE_IDLE, rev=8))
    win.trigger_compile()
    req_id2 = worker.compiles[-1][0]
    fail_resp = CompileProgram.Response()
    fail_resp.success = False
    fail_resp.request_id = req_id2
    d = CompileDiagnostic()
    d.severity = CompileDiagnostic.SEVERITY_ERROR
    d.stage = CompileDiagnostic.STAGE_COLLISION
    d.line_number = 2
    d.column_number = 1
    d.code = "ERR_COLLISION"
    d.message = "Collision detected"
    fail_resp.diagnostics.append(d)
    win.on_compile_finished(fail_resp)
    assert win.diag_table.rowCount() == 1
    assert 2 in win.editor._error_lines

    win.on_supervisor_offline("Heartbeat lost")
    assert win.lbl_state_badge.text() == "OFFLINE"
    win.close()


# ---------------------------------------------------------------------------
# 5. Debugging HMI ComplianceTab Headless Widget & Gain Bounds Parity
# ---------------------------------------------------------------------------
def test_debugging_compliance_tab_headless(qapp):
    class _StubDebugWorker(QObject):
        telemetry_signal = pyqtSignal(dict)
        state_signal = pyqtSignal(str, str)
        sysid_yaml_signal = pyqtSignal(str)
        sysid_preparation_signal = pyqtSignal()
        command_error_signal = pyqtSignal(str)
        estop_fault_signal = pyqtSignal(str)
        recovery_complete_signal = pyqtSignal()
        gripper_signal = pyqtSignal(object)
        motion_feedback_signal = pyqtSignal(int, float, float)

        def __init__(self):
            super().__init__()
            self.state_lock = threading.RLock()
            self.supervisor_state = SupervisorState()
            self.supervisor_state.mode = SupervisorState.MODE_NORMAL
            self.supervisor_state.revision = 5
            self.q_curr = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
            self.teaching = TeachingRecording()
            self.sent = []
            self.state = Lite6StateMachine.IDLE
            self.error_msg = ""
            self.sysid_preparation_status = ""
            self.last_gripper_rx_time = 0.0

        def gripper_ready(self):
            return False

        def _send_command(self, event, compliance=None, expected_revision=0, done=None):
            self.sent.append((event, compliance, expected_revision))
            if done:
                done(True)
            return True

    worker = _StubDebugWorker()
    tab = ComplianceTab(worker)
    try:
        # Spinbox ranges must exactly match motion_contract bounds!
        expected_ranges = {
            "joint_stiffness": (py_contract.MIN_JOINT_STIFFNESS, py_contract.MAX_JOINT_STIFFNESS),
            "joint_damping": (py_contract.MIN_JOINT_DAMPING, py_contract.MAX_JOINT_DAMPING),
            "translation_stiffness": (
                py_contract.MIN_TRANSLATION_STIFFNESS, py_contract.MAX_TRANSLATION_STIFFNESS
            ),
            "translation_damping": (
                py_contract.MIN_TRANSLATION_DAMPING, py_contract.MAX_TRANSLATION_DAMPING
            ),
            "rotation_stiffness": (
                py_contract.MIN_ROTATION_STIFFNESS, py_contract.MAX_ROTATION_STIFFNESS
            ),
            "rotation_damping": (
                py_contract.MIN_ROTATION_DAMPING, py_contract.MAX_ROTATION_DAMPING
            ),
            "nullspace_damping": (
                py_contract.MIN_NULLSPACE_DAMPING, py_contract.MAX_NULLSPACE_DAMPING
            ),
            "sensitivity": (
                py_contract.MIN_COMPLIANCE_SENSITIVITY, py_contract.MAX_COMPLIANCE_SENSITIVITY
            ),
        }
        for name, (lo, hi) in expected_ranges.items():
            f = tab.fields[name]
            assert f.minimum() == pytest.approx(lo, abs=1e-9), f"{name} min mismatch"
            assert f.maximum() == pytest.approx(hi, abs=1e-9), f"{name} max mismatch"

        # Mode selection toggles recapture checkbox cleanly (hidden in Drag Teaching).
        tab.mode.setCurrentIndex(0)
        assert not tab.recapture.isHidden()
        tab.mode.setCurrentIndex(2)
        assert tab.recapture.isHidden()

        # send() emits CMD_TEACH when in NORMAL, then switches to CMD_UPDATE_COMPLIANCE in same mode!
        tab.send()
        assert worker.sent[-1][0] == SupervisorCommand.Request.CMD_TEACH
        assert worker.sent[-1][2] == 5

        worker.supervisor_state.mode = SupervisorState.MODE_TEACH
        tab.send()
        assert worker.sent[-1][0] == SupervisorCommand.Request.CMD_UPDATE_COMPLIANCE

        # Teaching capture + valid JSON serialization with allow_nan=False.
        tab.capture_point()
        assert len(worker.teaching.points) == 1
        dumped = json.dumps(worker.teaching.document(), allow_nan=False)
        assert "lite6_encoder_teaching_v1" in dumped
    finally:
        tab.timer.stop()
        tab.close()

    # Test the actual main window under a comma-decimal system locale. The shared
    # validator must accept Python-compatible decimal input and reject separators.
    previous_locale = QLocale()
    window = None
    try:
        QLocale.setDefault(QLocale(QLocale.German, QLocale.Germany))
        window = PyQtHMI(worker)
        for text in ("1.5", "-0.25", "0.50"):
            assert window.float_validator.validate(text, len(text))[0] == QDoubleValidator.Acceptable
            assert math.isfinite(float(text))
        for text in ("1,5", "1,234", "1.234,5"):
            assert window.float_validator.validate(text, len(text))[0] != QDoubleValidator.Acceptable
        window.v_entry.setText("0.50")
        window.sync_v_entry_to_slider()
        assert window.v_slider.value() == 50
        assert window.v_var_val() == pytest.approx(0.5)
    finally:
        QLocale.setDefault(previous_locale)
        if window is not None:
            window.watchdog_timer.stop()
            window.gripper_timer.stop()
            window.compliance_tab.timer.stop()
            window.close()


# ---------------------------------------------------------------------------
# 6. StudioRosWorker Filtering, Watchdog, Timeout Sweep & Telemetry Logic
# ---------------------------------------------------------------------------
def test_studio_ros_worker_filtering_watchdog_and_telemetry(qapp):
    worker = StudioRosWorker()
    received_states = []
    offline_events = []
    delayed_ids = []
    cmd_results = []
    grip_results = []
    telemetry = []

    worker.studio_state_updated.connect(received_states.append)
    worker.supervisor_offline.connect(offline_events.append)
    worker.compile_delayed.connect(delayed_ids.append)
    worker.command_finished.connect(lambda c, ok, m: cmd_results.append((c, ok, m)))
    worker.gripper_finished.connect(lambda a, ok, m: grip_results.append((a, ok, m)))
    worker.telemetry_updated.connect(lambda q, dq, tcp: telemetry.append((q, dq, tcp)))

    # A) _on_studio_state monotonic (planner_epoch, revision) filtering & outage reset.
    def _st(epoch, rev, state=StudioState.STATE_IDLE):
        m = StudioState()
        m.planner_epoch = epoch
        m.revision = rev
        m.state = state
        m.controller_mode = ControllerStatus.MODE_NORMAL
        m.controller_fresh = True
        return m

    worker._on_studio_state(_st(10, 5))
    worker._on_studio_state(_st(10, 4))   # stale revision -> dropped
    worker._on_studio_state(_st(9, 99))   # stale epoch -> dropped
    worker._on_studio_state(_st(11, 1))   # rapid planner restart (epoch bump) -> accepted!
    assert [(m.planner_epoch, m.revision) for m in received_states] == [(10, 5), (11, 1)]

    # Prolonged outage (> 0.8 s) resets filter so a restarted planner with smaller epoch reconnects!
    worker._last_studio_rx_time = time.monotonic() - 1.0
    worker._on_studio_state(_st(2, 0, StudioState.STATE_RUNNING))
    assert received_states[-1].planner_epoch == 2

    # B) _check_supervisor_watchdog fires direct CTC E-STOP when heartbeat lost during RUNNING!
    class _FakeCtcClient:
        def __init__(self):
            self.reqs = []

        def service_is_ready(self):
            return True

        def call_async(self, req):
            self.reqs.append(req)

    fake_ctc = _FakeCtcClient()
    worker._last_studio_rx_time = time.monotonic() - 1.5
    worker._last_studio_state_code = StudioState.STATE_RUNNING
    worker._check_supervisor_watchdog(fake_ctc)
    assert len(fake_ctc.reqs) == 1
    assert fake_ctc.reqs[0].command == ControllerCommand.Request.CMD_ESTOP
    assert fake_ctc.reqs[0].expected_epoch == 0
    assert len(offline_events) == 1

    # C) _sweep_pending_timeouts: compile delayed (not canceled!), CMD_ESTOP direct fallback, gripper timeout.
    class _FakeFuture:
        def __init__(self):
            self.canceled = False

        def cancel(self):
            self.canceled = True

    f_comp, f_estop, f_grip = _FakeFuture(), _FakeFuture(), _FakeFuture()
    past = time.monotonic() - 1.0
    worker._direct_estop_sent = False
    worker._pending = {
        1: ("compile", {"request_id": 77}, f_comp, past),
        2: ("command", {"code": StudioCommand.Request.CMD_ESTOP, "ctc_cli": fake_ctc}, f_estop, past),
        3: ("gripper", {"action": 1}, f_grip, past),
    }
    worker._sweep_pending_timeouts(fake_ctc)
    assert delayed_ids == [77]
    assert not f_comp.canceled and 1 in worker._pending  # compile stays tracked!
    assert f_estop.canceled and cmd_results == [(StudioCommand.Request.CMD_ESTOP, False, "StudioCommand call timed out")]
    assert len(fake_ctc.reqs) == 2  # direct E-STOP fired on CMD_ESTOP timeout!
    assert f_grip.canceled and grip_results == [(1, False, "GripperCommand call timed out")]

    # D) _emit_telemetry: rejects stale/duplicate/NaN pods and handles writer restart seamlessly.
    class _FakeShmReader:
        def __init__(self):
            self.next_val = (None, 0)

        def read_joint_state(self):
            return self.next_val

    fake_shm = _FakeShmReader()
    now_ns = shm_client.steady_now_ns()

    def _pod(seq_val, stamp_ns, q0=0.1):
        p = shm_client.JointStatePod()
        for i in range(6):
            p.position[i] = q0
            p.velocity[i] = 0.0
        p.steady_stamp_ns = stamp_ns
        p.sequence = seq_val
        p.valid = 1
        return p, seq_val

    # Stale pod (> 100 ms old) ignored.
    fake_shm.next_val = _pod(10, now_ns - 200_000_000)
    worker._emit_telemetry(fake_shm, None, None, None)
    assert len(telemetry) == 0

    # Valid fresh pod emitted; exact duplicate seq ignored.
    fake_shm.next_val = _pod(10, now_ns - 1_000_000, q0=0.25)
    worker._emit_telemetry(fake_shm, None, None, None)
    worker._emit_telemetry(fake_shm, None, None, None)
    assert len(telemetry) == 1
    assert telemetry[0][0][0] == pytest.approx(0.25)

    # NaN position pod ignored.
    fake_shm.next_val = _pod(11, now_ns - 500_000, q0=math.nan)
    worker._emit_telemetry(fake_shm, None, None, None)
    assert len(telemetry) == 1

    # Writer restart (seq drops from 11 -> 1 while steady_stamp_ns strictly advances) accepted!
    fake_shm.next_val = _pod(1, now_ns - 100_000, q0=0.42)
    worker._emit_telemetry(fake_shm, None, None, None)
    assert len(telemetry) == 2
    assert telemetry[1][0][0] == pytest.approx(0.42)

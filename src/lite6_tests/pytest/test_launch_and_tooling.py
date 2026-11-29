"""Tier-2 launch-file contracts and self-tests of the V&V tooling.

1. Both bringup launch files only reference installed executables and configuration files,
   expose the documented arguments, start the planner/HMI only after the controller spawner
   exits, and honor ``viewer:=false gui:=false`` (the headless mode the live suites use).
2. The result summarizer, hygiene checker and gcov coverage reporter that produce the
   evidence of every run are themselves verified against synthetic inputs, so a broken tool
   cannot silently report a passing run.
"""

import importlib.util
import json
import os
import pathlib
import shutil
import subprocess
import sys
import textwrap

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

pytestmark = pytest.mark.unit

TESTS_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = TESTS_ROOT / "scripts"


def _text(context, value):
    if value is None or isinstance(value, str):
        return value
    return perform_substitutions(context, value)


def _load_launch(name):
    path = pathlib.Path(get_package_share_directory("lite6_bringup")) / "launch" / name
    assert path.is_file(), path
    return PythonLaunchDescriptionSource(str(path)).get_launch_description(LaunchContext())


def _walk(entities, gated=False):
    """Yield (entity, started_by_event_handler) for every entity, including handler actions."""
    for entity in entities:
        yield entity, gated
        if isinstance(entity, RegisterEventHandler):
            for _, sub_entities in entity.describe_conditional_sub_entities():
                yield from _walk(sub_entities, gated=True)


def _nodes(description):
    context = LaunchContext()
    return [{"package": _text(context, entity.node_package),
             "executable": _text(context, entity.node_executable),
             "condition": entity.condition, "gated": gated}
            for entity, gated in _walk(description.entities) if isinstance(entity, Node)]


# ---------------------------------------------------------------------------
# 1. Bringup Launch Contracts
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("launch_file,arguments,gated_nodes", [
    ("system_bringup.launch.py",
     {"viewer": "true", "viewer_fps": "60", "viewer_shadows": "false", "viewer_shadow": "false"},
     {("lite6_planner", "lite6_planner_node"), ("lite6_hmi", "gui_main")}),
    ("studio_bringup.launch.py",
     {"viewer": "true", "gui": "true", "viewer_fps": "60", "viewer_shadows": "false",
      "viewer_shadow": "false"},
     {("lite6_studio_planner", "lite6_studio_planner_node"), ("lite6_studio_hmi", "studio_gui")}),
])
def test_bringup_launch_files_reference_installed_executables(launch_file, arguments, gated_nodes):
    description = _load_launch(launch_file)
    context = LaunchContext()
    declared = {entity.name: _text(context, entity.default_value)
                for entity, _ in _walk(description.entities)
                if isinstance(entity, DeclareLaunchArgument)}
    assert declared == arguments

    nodes = _nodes(description)
    started = {(node["package"], node["executable"]) for node in nodes}
    assert {("controller_manager", "ros2_control_node"),
            ("lite6_hardware", "robot_description_publisher"),
            ("lite6_hardware", "mujoco_viewer"), ("controller_manager", "spawner")} <= started
    for node in nodes:
        executable = (pathlib.Path(get_package_prefix(node["package"])) / "lib" /
                      node["package"] / node["executable"])
        assert executable.is_file() and os.access(executable, os.X_OK), (
            f"{launch_file}: {node['package']}/{node['executable']} is not an installed executable")
    # The upper layer must never race the controller: it starts when the spawner exits.
    assert {(n["package"], n["executable"]) for n in nodes if n["gated"]} == gated_nodes

    # Headless mode used by the live suites disables the viewer (and the studio GUI).
    headless = LaunchContext()
    headless.launch_configurations.update({"viewer": "false", "gui": "false"})
    conditional = {(n["package"], n["executable"]): n["condition"] for n in nodes if n["condition"]}
    assert ("lite6_hardware", "mujoco_viewer") in conditional
    for key, condition in conditional.items():
        assert not condition.evaluate(headless), f"{key} still starts with viewer:=false gui:=false"


def test_controller_configuration_files_define_the_launched_controller():
    config = pathlib.Path(get_package_share_directory("lite6_hardware")) / "config"
    main = yaml.safe_load((config / "ros2_controllers.yaml").read_text(encoding="utf-8"))
    compliance = yaml.safe_load(
        (config / "controllers_compliance_mode.yaml").read_text(encoding="utf-8"))
    manager = main["controller_manager"]["ros__parameters"]
    assert manager["update_rate"] == 1000
    assert manager["ctc_controller"]["type"] == "lite6_controllers/Lite6CTCController"
    gains = main["ctc_controller"]["ros__parameters"]
    for key in ("kp", "kv", "ki", "antiwindup_gain", "integral_max_effort", "armature",
                "friction_v_nominal", "friction_c_nominal"):
        assert len(gains[key]) == 6 and all(float(v) >= 0.0 for v in gains[key]), key
    assert "compliance" in compliance["ctc_controller"]["ros__parameters"]


# ---------------------------------------------------------------------------
# 2. Tooling Self-Tests
# ---------------------------------------------------------------------------
def _run(script, *args, cwd=None):
    return subprocess.run([sys.executable, str(SCRIPTS / script), *map(str, args)],
                          capture_output=True, text=True, timeout=120, cwd=cwd, check=False)


def _gtest_xml(path, cases):
    body = "".join(
        f'<testcase name="{name}" classname="lite6_tests.Suite" time="0.5">'
        + ('<failure message="boom">detail</failure>' if outcome == "failed" else "")
        + ('<skipped message="not here"/>' if outcome == "skipped" else "")
        + "</testcase>" for name, outcome in cases)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f'<?xml version="1.0"?><testsuites><testsuite name="Suite">{body}'
                    "</testsuite></testsuites>", encoding="utf-8")


def test_result_summarizer_reports_failures_flakes_skips_and_ignores_ctest_xml(tmp_path):
    _gtest_xml(tmp_path / "iteration_1/unit_results/a.gtest.xml",
               [("Stable", "passed"), ("Flaky", "passed"), ("Broken", "failed"),
                ("Skipped", "skipped")])
    _gtest_xml(tmp_path / "iteration_2/unit_results/a.gtest.xml",
               [("Stable", "passed"), ("Flaky", "failed"), ("Broken", "failed"),
                ("Skipped", "skipped")])
    (tmp_path / "iteration_1/Test.xml").write_text("<Site><Testing/></Site>", encoding="utf-8")
    result = _run("summarize_results.py", tmp_path)
    assert result.returncode == 1, result.stdout + result.stderr
    summary = json.loads((tmp_path / "summary.json").read_text(encoding="utf-8"))
    verdicts = {entry["name"]: entry["verdict"] for entry in summary["tests"]}
    assert verdicts == {"Stable": "passed", "Flaky": "flaky", "Broken": "failed",
                        "Skipped": "skipped"}
    assert summary["iterations"] == 2
    assert summary["counts"] == {"passed": 1, "failed": 1, "skipped": 1, "flaky": 1}
    assert all("Test.xml" not in report for report in summary["reports"])
    markdown = (tmp_path / "summary.md").read_text(encoding="utf-8")
    assert "| unit | lite6_tests.Suite | Flaky | FLAKY | PF |" in markdown
    assert "`lite6_tests.Suite.Broken` (iteration 2): boom" in markdown

    clean = tmp_path / "clean"
    _gtest_xml(clean / "unit_results/a.gtest.xml", [("Only", "passed")])
    assert _run("summarize_results.py", clean).returncode == 0
    empty = tmp_path / "empty"
    empty.mkdir()
    assert _run("summarize_results.py", empty).returncode == 2


def test_hygiene_checker_detects_only_leaks_created_after_the_baseline(tmp_path):
    euid = os.geteuid()
    preexisting = pathlib.Path(f"/dev/shm/lite6_shm_ut_tooling_{os.getpid()}_a_state_v1_{euid}")
    leaked = pathlib.Path(f"/dev/shm/lite6_shm_ut_tooling_{os.getpid()}_b_state_v1_{euid}")
    try:
        preexisting.write_bytes(b"")
        assert _run("check_hygiene.py", "snapshot", "--output", tmp_path / "base.json").returncode == 0
        verify = ("check_hygiene.py", "verify", "--baseline", tmp_path / "base.json",
                  "--output", tmp_path / "report.json")
        assert _run(*verify).returncode == 0, "A pre-existing segment is not a leak of this run"
        leaked.write_bytes(b"")
        result = _run(*verify)
        assert result.returncode == 1
        report = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
        assert report["leaked_test_shm"] == [leaked.name]
        assert preexisting.name in report["preexisting_shm"]
    finally:
        for path in (preexisting, leaked):
            path.unlink(missing_ok=True)


@pytest.mark.skipif(shutil.which("g++") is None or shutil.which("gcov") is None,
                    reason="g++/gcov unavailable")
def test_coverage_reporter_counts_executed_and_unexecuted_production_lines(tmp_path):
    source_root = tmp_path / "src"
    production = source_root / "demo_pkg" / "src"
    production.mkdir(parents=True)
    (production / "covered.cpp").write_text(textwrap.dedent("""\
        int classify(int value)
        {
          if (value > 0) {
            return 1;
          }
          return -1;
        }
        int main() { return classify(3) == 1 ? 0 : 1; }
        """), encoding="utf-8")
    (production / "never_run.cpp").write_text(
        "int unused(int a)\n{\n  return a * 2;\n}\n", encoding="utf-8")
    tests_dir = source_root / "lite6_tests" / "src"
    tests_dir.mkdir(parents=True)
    (tests_dir / "test_only.cpp").write_text("int helper() { return 0; }\n", encoding="utf-8")
    build = tmp_path / "build"
    build.mkdir()
    for name, src in (("covered", production / "covered.cpp"),
                      ("never_run", production / "never_run.cpp"),
                      ("test_only", tests_dir / "test_only.cpp")):
        subprocess.run(["g++", "--coverage", "-O0", "-c", str(src), "-o", str(build / f"{name}.o")],
                       check=True, cwd=build, timeout=120)
    subprocess.run(["g++", "--coverage", str(build / "covered.o"), "-o", str(build / "demo")],
                   check=True, cwd=build, timeout=120)
    subprocess.run([str(build / "demo")], check=True, cwd=build, timeout=30)

    out = tmp_path / "report"
    result = _run("coverage_report.py", "--build-base", build, "--source-root", source_root,
                  "--output-dir", out)
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads((out / "coverage_cpp.json").read_text(encoding="utf-8"))
    files = {entry["file"]: entry for entry in report["files"]}
    assert set(files) == {"demo_pkg/src/covered.cpp", "demo_pkg/src/never_run.cpp"}, (
        "Test sources must be excluded and never-executed objects included")
    covered = files["demo_pkg/src/covered.cpp"]
    assert covered["uncovered_lines"] == [6], "Only the untaken `return -1;` is uncovered"
    assert files["demo_pkg/src/never_run.cpp"]["covered_lines"] == 0
    assert 0.0 < report["overall"]["line_percent"] < 100.0
    gate = _run("coverage_report.py", "--build-base", build, "--source-root", source_root,
                "--output-dir", out, "--fail-under", "99.9")
    assert gate.returncode == 1


def test_live_session_shm_pattern_matches_every_test_namespace_convention():
    spec = importlib.util.spec_from_file_location(
        "lite6_hil_conftest_under_test", TESTS_ROOT / "hil" / "conftest.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    pattern = module.TEST_SHM_PATTERN
    euid = os.geteuid()
    owned = {
        f"lite6_shm_hil_debug_4242_0a1b2c3d_state_v1_{euid}": "4242",
        f"lite6_shm_hil_studio_17_ffee0011_perturb_v1_{euid}": "17",
        f"lite6_shm_ut_hw_99_sysid_v1_{euid}": "99",
        f"lite6_shm_ut_ipc_5_wrongsz_state_v1_{euid}": "5",
        f"lite6_shm_pytest_shm_31_2_state_v1_{euid}": "31",
    }
    for name, pid in owned.items():
        match = pattern.match(name)
        assert match and match.group(1) == pid, name
    for name in (f"lite6_shm_default_state_v1_{euid}", f"lite6_shm_studio_state_v1_{euid}"):
        assert pattern.match(name) is None, "Interactive namespaces must never be cleaned"

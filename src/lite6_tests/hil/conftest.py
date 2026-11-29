"""Live-simulation session guards.

* Exclusive cross-workspace lock: two live sessions would compete for the 10 kHz physics and
  1 kHz control threads and trigger legitimate freshness E-STOPs.
* Preflight: refuse to start next to a foreign simulation backend (override with
  LITE6_ALLOW_FOREIGN_SIMULATION=1) and remove test SHM segments whose owning process is gone.
* Per-test wall-clock budget (``@pytest.mark.live_timeout(seconds)``, default 240 s): on expiry
  all thread stacks are written to the test's artifacts and the test fails, so fixture teardown
  still stops the backend instead of the whole run hanging.
* Postflight: the session fails if any test SHM segment of this session survives.
* Persists every pytest phase outcome next to the live test's logs and telemetry.
"""
import faulthandler
import fcntl
import json
import os
import pathlib
import re
import signal
import time

import pytest

DEFAULT_LIVE_TIMEOUT_S = 240.0
BACKEND_EXECUTABLES = {
    "ros2_control_node", "robot_description_publisher", "lite6_planner_node",
    "lite6_studio_planner_node", "mujoco_viewer", "studio_gui", "gui_main",
}
# Namespaces created by this test suite: <prefix>_<owner pid>_...
TEST_SHM_PATTERN = re.compile(
    r"^lite6_shm_(?:hil_debug|hil_studio|ut_[a-z]+|pytest_shm)_(\d+)(?:_|$)")


class LiveTestTimeout(Exception):
    """Raised in the main thread when a live test exceeds its wall-clock budget."""


def _session_dir() -> pathlib.Path:
    root = pathlib.Path(os.environ.get("LITE6_TEST_ARTIFACT_DIR", "test_artifacts")).resolve()
    root.mkdir(parents=True, exist_ok=True)
    return root


def _pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def foreign_backend_processes():
    """Backend processes of this user that this pytest session did not start."""
    found = []
    euid = os.geteuid()
    for proc in pathlib.Path("/proc").glob("[0-9]*"):
        try:
            if proc.stat().st_uid != euid:
                continue
            argv = [token for token in (proc / "cmdline").read_bytes().split(b"\0") if token]
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        names = {os.path.basename(token.decode(errors="replace")) for token in argv}
        if names & BACKEND_EXECUTABLES:
            found.append({"pid": int(proc.name),
                          "cmdline": b" ".join(argv).decode(errors="replace")[:300]})
    return found


def stale_test_shm_segments():
    """Test SHM segments whose owning process no longer exists."""
    stale = []
    for path in pathlib.Path("/dev/shm").glob("lite6_shm_*"):
        match = TEST_SHM_PATTERN.match(path.name)
        if match and not _pid_alive(int(match.group(1))):
            stale.append(path)
    return stale


@pytest.fixture(scope="session", autouse=True)
def exclusive_live_simulation():
    # Share the lock across workspace checkouts and direct pytest invocations.
    with open(f"/tmp/lite6_live_tests_{os.geteuid()}.lock", "a", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            pytest.exit("Another live simulation test session owns the test lock", returncode=3)
        preflight = {"started_wall_time": time.time(), "pid": os.getpid()}
        foreign = foreign_backend_processes()
        preflight["foreign_backend_processes"] = foreign
        removed = []
        for path in stale_test_shm_segments():
            try:
                path.unlink()
                removed.append(str(path))
            except FileNotFoundError:
                pass
        preflight["removed_stale_test_shm"] = removed
        session_dir = _session_dir()
        preflight_file = session_dir / f"live_session_preflight_{os.getpid()}.json"
        preflight_file.write_text(json.dumps(preflight, indent=2), encoding="utf-8")
        if foreign and os.environ.get("LITE6_ALLOW_FOREIGN_SIMULATION") != "1":
            pytest.exit(
                "Foreign simulation backend processes are running; live results would be subject "
                f"to CPU contention and watchdog E-STOPs. Stop them (see {preflight_file}) or set "
                "LITE6_ALLOW_FOREIGN_SIMULATION=1.", returncode=3)
        yield
        # Every fixture already verified its own cleanup; this catches anything that escaped.
        leaked = [str(path) for path in pathlib.Path("/dev/shm").glob("lite6_shm_*")
                  if (match := TEST_SHM_PATTERN.match(path.name)) and
                  int(match.group(1)) == os.getpid()]
        (session_dir / f"live_session_postflight_{os.getpid()}.json").write_text(json.dumps({
            "finished_wall_time": time.time(), "leaked_session_shm": leaked,
        }, indent=2), encoding="utf-8")
        fcntl.flock(lock, fcntl.LOCK_UN)
        assert not leaked, f"Live session leaked SHM segments: {leaked}"


def _artifact_dir(item):
    for key, value in item.user_properties:
        if key == "artifacts":
            return pathlib.Path(value)
    return None


def _budget(item) -> float:
    marker = item.get_closest_marker("live_timeout")
    if marker is None:
        return float(os.environ.get("LITE6_LIVE_TEST_TIMEOUT_S", DEFAULT_LIVE_TIMEOUT_S))
    return float(marker.args[0])


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_setup(item):
    budget = _budget(item)

    def on_timeout(signum, frame):
        target = _artifact_dir(item) or _session_dir()
        with open(target / "timeout_stacks.txt", "w", encoding="utf-8") as stream:
            faulthandler.dump_traceback(file=stream, all_threads=True)
        raise LiveTestTimeout(
            f"{item.nodeid} exceeded its {budget:.0f} s live-test budget; "
            f"thread stacks saved to {target / 'timeout_stacks.txt'}")

    item._previous_alarm_handler = signal.signal(signal.SIGALRM, on_timeout)
    signal.setitimer(signal.ITIMER_REAL, budget)
    # Backstop: if the main thread is stuck inside native code, still dump the stacks.
    faulthandler.dump_traceback_later(budget + 60.0, repeat=False)
    yield


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_teardown(item, nextitem):
    # Teardown stops the backend with its own bounded escalation; never interrupt it.
    signal.setitimer(signal.ITIMER_REAL, 0)
    faulthandler.cancel_dump_traceback_later()
    previous = getattr(item, "_previous_alarm_handler", None)
    if previous is not None:
        signal.signal(signal.SIGALRM, previous)
    yield


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    report = outcome.get_result()
    # Fixtures consult the call outcome to decide whether to add teardown-time invariant checks.
    setattr(item, "rep_" + report.when, report)
    path = _artifact_dir(item)
    if path is not None:
        (path / f"pytest_{report.when}.json").write_text(json.dumps({
            "nodeid": report.nodeid, "outcome": report.outcome, "duration": report.duration,
            "failure": str(report.longrepr) if report.failed else "",
        }, indent=2), encoding="utf-8")

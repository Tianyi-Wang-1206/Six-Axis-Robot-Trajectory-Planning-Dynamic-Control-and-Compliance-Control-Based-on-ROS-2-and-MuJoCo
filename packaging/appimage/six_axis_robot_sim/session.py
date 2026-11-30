"""One simulation session: start a stack through the wrapper launch file, stop it, clean up.

Shared by the launcher window, the command line and the smoke test. `ros2 launch` runs as the
leader of a new process session, so every process it starts can be found and stopped by session
ID, even a node that moved itself into another process group.
"""

from __future__ import annotations

import dataclasses
import fcntl
import itertools
import os
import random
import re
import signal
import subprocess
import threading
import time
from pathlib import Path
from typing import Callable, Optional

LAUNCH_FILE = Path(__file__).resolve().parent / 'launch' / 'app.launch.py'


@dataclasses.dataclass(frozen=True)
class Stack:
    key: str
    title: str
    hmi_executable: str


STACKS = {
    'studio': Stack('studio', 'Studio', 'studio_gui'),
    'debug': Stack('debug', 'Debugging', 'gui_main'),
}

# Names below are defined by the code under src/ and must match it exactly: the backend
# executables and the lock file are the same ones the live test suite checks (hil/conftest.py of
# the test package), so an AppImage session and a live test run never compete for the 10 kHz
# physics thread.
BACKEND_EXECUTABLES = frozenset({
    'ros2_control_node', 'robot_description_publisher', 'lite6_planner_node',
    'lite6_studio_planner_node', 'mujoco_viewer', 'studio_gui', 'gui_main',
})
LOCK_PATH = Path(f'/tmp/lite6_live_tests_{os.geteuid()}.lock')
SHM_DIR = Path('/dev/shm')
# Segment name prefix and namespace variable of the shared-memory bridge (src/, C++ and Python).
SHM_PREFIX = 'lite6_shm_'
SHM_NAMESPACE_VARIABLE = 'LITE6_SHM_NAMESPACE'
NAMESPACE_PREFIX = 'appimage'
# The live tests use ROS domains 10..49; stay clear of them and of the default domain 0.
DOMAIN_RANGE = (50, 99)

# Qt scaling variables replaced by display.apply_ui_scale().
SCALING_VARIABLES = (
    'QT_SCALE_FACTOR', 'QT_SCREEN_SCALE_FACTORS', 'QT_AUTO_SCREEN_SCALE_FACTOR',
    'QT_ENABLE_HIGHDPI_SCALING', 'QT_FONT_DPI', 'QT_USE_PHYSICAL_DPI',
    'QT_SCALE_FACTOR_ROUNDING_POLICY',
)
# Variables the AppImage overrides (AppRun, display.py); host values are kept as
# ROBOT_SIM_HOST_<name> so that host programs can be started with the original environment.
OVERRIDDEN_VARIABLES = (
    'LD_LIBRARY_PATH', 'PATH', 'PYTHONPATH', 'PYTHONHOME', 'PYTHONNOUSERSITE',
    'PYTHONDONTWRITEBYTECODE', 'PYTHONSTARTUP', 'PYTHONUSERBASE', 'AMENT_PREFIX_PATH',
    'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'ROS_DISTRO', 'ROS_VERSION', 'ROS_PYTHON_VERSION',
    'ROS_PACKAGE_PATH', 'RMW_IMPLEMENTATION', 'QT_PLUGIN_PATH', 'QT_QPA_PLATFORM',
    'QT_QPA_PLATFORM_PLUGIN_PATH', 'QML2_IMPORT_PATH', *SCALING_VARIABLES,
)
HOST_PREFIX = 'ROBOT_SIM_HOST_'

_LAUNCH_ARGUMENT = re.compile(r'^([A-Za-z_][A-Za-z0-9_]*):=(.*)$')
_LOG_DIR = re.compile(r'All log files can be found below (\S+)')
_sequence = itertools.count(1)


class SessionError(RuntimeError):
    """A session cannot be started."""


class ForeignBackendError(SessionError):
    """Simulation processes not started by this session are already running."""

    def __init__(self, processes: list[tuple[int, str]]):
        self.processes = processes
        listing = '\n'.join(f'  PID {pid}: {cmd}' for pid, cmd in processes[:6])
        super().__init__(f'Another robot simulation is already running:\n{listing}')


@dataclasses.dataclass
class LaunchOptions:
    # The viewer always uses the bringup's default frame rate (60 FPS).
    viewer: bool = True
    viewer_shadow: bool = False
    viewer_shadows: bool = False
    gui: bool = True  # Studio only; the Debugging bringup always opens its HMI.

    def arguments(self, stack: str) -> list[str]:
        def flag(value: bool) -> str:
            return 'true' if value else 'false'
        args = [f'viewer:={flag(self.viewer)}', f'viewer_shadow:={flag(self.viewer_shadow)}',
                f'viewer_shadows:={flag(self.viewer_shadows)}']
        if stack == 'studio':
            args.append(f'gui:={flag(self.gui)}')
        return args

    @classmethod
    def from_arguments(cls, stack: str, tokens: list[str]) -> 'LaunchOptions':
        """Parse `name:=value` command-line tokens."""
        options = cls()
        for token in tokens:
            match = _LAUNCH_ARGUMENT.match(token)
            if not match:
                raise SessionError(f"expected name:=value, got '{token}'")
            name, value = match.groups()
            if name in ('viewer', 'viewer_shadow', 'viewer_shadows', 'gui'):
                if name == 'gui' and stack != 'studio':
                    raise SessionError('gui:= is only supported by the Studio version')
                if value.lower() not in ('true', 'false'):
                    raise SessionError(f'{name} must be true or false')
                setattr(options, name, value.lower() == 'true')
            else:
                raise SessionError(f"unknown launch argument '{name}'")
        return options


@dataclasses.dataclass
class SessionReport:
    exit_code: Optional[int]
    user_stopped: bool
    terminated_leftovers: list[int]
    remaining_processes: list[int]
    removed_segments: list[str]
    remaining_segments: list[str]

    @property
    def clean(self) -> bool:
        return not self.remaining_processes and not self.remaining_segments


# -- process and shared-memory helpers ------------------------------------------------------------

def _proc_stat(pid: int) -> Optional[tuple[str, int]]:
    """(state, session id) of a process, or None if it is gone."""
    try:
        data = Path(f'/proc/{pid}/stat').read_text()
    except OSError:
        return None
    fields = data[data.rindex(')') + 2:].split()
    return fields[0], int(fields[3])


def _argv(pid: int) -> list[str]:
    try:
        raw = Path(f'/proc/{pid}/cmdline').read_bytes()
    except OSError:
        return []
    return [token.decode(errors='replace') for token in raw.split(b'\0') if token]


def pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def session_members(sid: int) -> list[int]:
    """Live (non-zombie) processes of a process session."""
    members = []
    for entry in Path('/proc').iterdir():
        if entry.name.isdigit():
            stat = _proc_stat(int(entry.name))
            if stat and stat[1] == sid and stat[0] != 'Z':
                members.append(int(entry.name))
    return sorted(members)


def foreign_backend_processes() -> list[tuple[int, str]]:
    """Backend processes of this user, like the live test suite's preflight check."""
    found = []
    uid = os.geteuid()
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            if entry.stat().st_uid != uid:
                continue
        except OSError:
            continue
        argv = _argv(int(entry.name))
        if {os.path.basename(token) for token in argv} & BACKEND_EXECUTABLES:
            found.append((int(entry.name), ' '.join(argv)[:200]))
    return found


def namespace_segments(namespace: str) -> list[Path]:
    return sorted(SHM_DIR.glob(f'{SHM_PREFIX}{namespace}_*_{os.geteuid()}'))


def sweep_stale_segments() -> list[str]:
    """Remove segments of AppImage sessions whose launcher process no longer exists."""
    pattern = re.compile(rf'^{SHM_PREFIX}{NAMESPACE_PREFIX}_(\d+)_\d+_.+_{os.geteuid()}$')
    removed = []
    for path in SHM_DIR.glob(f'{SHM_PREFIX}{NAMESPACE_PREFIX}_*'):
        match = pattern.match(path.name)
        if match and not pid_alive(int(match.group(1))):
            try:
                path.unlink()
                removed.append(path.name)
            except OSError:
                pass
    return removed


def host_environment() -> dict[str, str]:
    """Environment for starting host programs (xdg-open, ...) without the bundled libraries."""
    env = dict(os.environ)
    for var in OVERRIDDEN_VARIABLES:
        host_value = env.pop(f'{HOST_PREFIX}{var}', None)
        if host_value is None:
            env.pop(var, None)
        else:
            env[var] = host_value
    return {key: value for key, value in env.items() if not key.startswith(HOST_PREFIX)}


def _choose_domain() -> int:
    configured = os.environ.get('ROS_DOMAIN_ID', '')
    if configured.isdigit() and 0 <= int(configured) <= 232:
        return int(configured)
    return random.randint(*DOMAIN_RANGE)


class _SimulationLock:
    def __init__(self):
        self._file = None

    def acquire(self) -> None:
        handle = open(LOCK_PATH, 'a', encoding='utf-8')
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            handle.close()
            raise SessionError(
                'Another robot simulation (or the live test suite) is already running on this '
                f'computer ({LOCK_PATH} is locked). Stop it first.') from None
        self._file = handle

    def release(self) -> None:
        if self._file is not None:
            fcntl.flock(self._file, fcntl.LOCK_UN)
            self._file.close()
            self._file = None


# -- session ----------------------------------------------------------------------------------------

class Session:
    """A running Studio or Debugging stack."""

    def __init__(self, stack: str, options: LaunchOptions,
                 on_output: Optional[Callable[[str], None]] = None,
                 env: Optional[dict[str, str]] = None):
        if stack not in STACKS:
            raise SessionError(f"unknown stack '{stack}'")
        self.stack = STACKS[stack]
        self.options = options
        self.on_output = on_output
        self.extra_env = dict(env or {})
        self.process: Optional[subprocess.Popen] = None
        self.namespace = ''
        self.domain_id: Optional[int] = None
        self.log_dir: Optional[str] = None
        self.removed_stale: list[str] = []
        self._lock = _SimulationLock()
        self._finish_mutex = threading.Lock()
        self._report: Optional[SessionReport] = None
        self._user_stopped = False

    @property
    def pid(self) -> Optional[int]:
        return self.process.pid if self.process else None

    def start(self, allow_foreign: bool = False) -> None:
        self.removed_stale = sweep_stale_segments()
        foreign = foreign_backend_processes()
        if foreign and not allow_foreign:
            raise ForeignBackendError(foreign)
        self._lock.acquire()
        try:
            self.namespace = f'{NAMESPACE_PREFIX}_{os.getpid()}_{next(_sequence)}'
            self.domain_id = _choose_domain()
            env = dict(os.environ)
            env.update({
                SHM_NAMESPACE_VARIABLE: self.namespace,
                'ROS_DOMAIN_ID': str(self.domain_id),
                'RCUTILS_COLORIZED_OUTPUT': '0',
                'PYTHONUNBUFFERED': '1',
            })
            env.update(self.extra_env)
            command = ['ros2', 'launch', str(LAUNCH_FILE), f'stack:={self.stack.key}',
                       *self.options.arguments(self.stack.key)]
            capture = self.on_output is not None
            self.process = subprocess.Popen(
                command, env=env, stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE if capture else None,
                stderr=subprocess.STDOUT if capture else None,
                start_new_session=True, text=True, errors='replace', bufsize=1)
        except BaseException:
            self._lock.release()
            raise
        if self.on_output is not None:
            threading.Thread(target=self._pump_output, name='robot-sim-launch-output',
                             daemon=True).start()

    def _pump_output(self) -> None:
        assert self.process is not None and self.process.stdout is not None
        for line in self.process.stdout:
            line = line.rstrip('\n')
            match = _LOG_DIR.search(line)
            if match:
                self.log_dir = match.group(1)
            try:
                self.on_output(line)
            except Exception:  # A closed window must not kill the reader thread.
                pass
        self.process.stdout.close()

    def poll(self) -> Optional[int]:
        return self.process.poll() if self.process else None

    def members(self) -> list[int]:
        return session_members(self.process.pid) if self.process else []

    def processes_named(self, executable: str) -> list[int]:
        return [pid for pid in self.members()
                if executable in {os.path.basename(token) for token in _argv(pid)}]

    def _signal_members(self, signum: int) -> None:
        for pid in self.members():
            try:
                os.kill(pid, signum)
            except OSError:
                pass

    def stop(self, grace: float = 20.0) -> SessionReport:
        """Stop the stack like Ctrl+C would, escalating if it does not exit in time."""
        self._user_stopped = True
        self._terminate_launch(grace)
        return self.finish()

    def _terminate_launch(self, grace: float) -> None:
        if self.process is not None and self.process.poll() is None:
            try:
                # ros2 launch forwards SIGINT, then SIGTERM/SIGKILL after its own timeouts.
                os.kill(self.process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self.process.wait(grace)
            except subprocess.TimeoutExpired:
                self._signal_members(signal.SIGTERM)
                try:
                    self.process.wait(5.0)
                except subprocess.TimeoutExpired:
                    self._signal_members(signal.SIGKILL)
                    self.process.wait()

    def finish(self) -> SessionReport:
        """Clean up after the launch process exited: leftover processes, SHM segments, lock."""
        self._terminate_launch(20.0)
        with self._finish_mutex:
            if self._report is not None:
                return self._report
            exit_code = None
            terminated: list[int] = []
            if self.process is not None:
                exit_code = self.process.returncode
                terminated = self.members()
                if terminated:
                    self._signal_members(signal.SIGTERM)
                    deadline = time.monotonic() + 5.0
                    while self.members() and time.monotonic() < deadline:
                        time.sleep(0.1)
                    self._signal_members(signal.SIGKILL)
                    deadline = time.monotonic() + 2.0
                    while self.members() and time.monotonic() < deadline:
                        time.sleep(0.05)
            removed = []
            for path in namespace_segments(self.namespace) if self.namespace else []:
                try:
                    path.unlink()
                    removed.append(path.name)
                except OSError:
                    pass
            self._lock.release()
            self._report = SessionReport(
                exit_code=exit_code,
                user_stopped=self._user_stopped,
                terminated_leftovers=terminated,
                remaining_processes=self.members(),
                removed_segments=removed,
                remaining_segments=[p.name for p in namespace_segments(self.namespace)]
                if self.namespace else [],
            )
            return self._report

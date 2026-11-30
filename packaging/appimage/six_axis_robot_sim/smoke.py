"""End-to-end smoke test (--smoke-test): start a stack headlessly, move the robot, stop, verify.

Studio:    boot to IDLE, compile a three-move program, run it to completion, then quit the IDE
           and expect the wrapper launch file to shut the whole stack down by itself.
Debugging: boot to MODE_NORMAL, execute one MoveJ through the supervisor, then stop the session
           the way the launcher's Stop button does.
Both end with checks that no process and no shared-memory segment of the session is left. With
--strict-bundle, every shared library mapped by the session must come from the AppImage, from
the excludelist, or be a dependency of an excludelist library.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from . import APP_ID
from .session import LaunchOptions, Session, namespace_segments

# Joint move, then two Cartesian moves (IK, blending and TOPP); the live suite compiles the same
# program successfully in test_studio_compile_diagnostics_errors_and_warnings.
STUDIO_PROGRAM = (
    'MoveJ([0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=1.0, acc=1.0)\n'
    'MoveL(Pose(xyz=[0.24, -0.05, 0.25], rpy=[3.14159, 0.0, 0.0]), vel=0.8, acc=0.8, blend=0.5)\n'
    'MoveL(Pose(xyz=[0.24,  0.05, 0.25], rpy=[3.14159, 0.0, 0.0]), vel=0.8, acc=0.8)\n'
)
DEBUG_TARGET = [0.0, 0.35, 1.0, 0.0, 0.65, 0.0]


class SmokeFailure(Exception):
    pass


class Smoke:
    def __init__(self, stack: str, artifacts: Path | None, timeout: float, viewer: bool):
        self.stack = stack
        self.artifacts = artifacts
        self.timeout = timeout
        self.viewer = viewer
        self.lines: list[str] = []
        self.lines_lock = threading.Lock()
        self.steps: list[dict] = []
        self.started = time.monotonic()
        # Headless by default; with --viewer the HMI uses the platform AppRun selected (xcb).
        env = {} if viewer else {'QT_QPA_PLATFORM': 'offscreen'}
        self.session = Session(stack, LaunchOptions(viewer=viewer, gui=True),
                               on_output=self._output, env=env)
        self.node = None
        self.executor = None

    def _output(self, line: str) -> None:
        with self.lines_lock:
            self.lines.append(line)

    def step(self, text: str) -> None:
        elapsed = time.monotonic() - self.started
        print(f'[smoke {elapsed:6.1f}s] {text}', flush=True)
        self.steps.append({'t': round(elapsed, 2), 'step': text})

    def tail(self, count: int = 40) -> str:
        with self.lines_lock:
            return '\n'.join(self.lines[-count:])

    # -- ROS helpers -------------------------------------------------------------------------------

    def spin_until(self, predicate, timeout: float, what: str):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
            value = predicate()
            if value:
                return value
            if self.session.poll() is not None:
                raise SmokeFailure(f'launch exited while waiting for {what}\n{self.tail()}')
        raise SmokeFailure(f'timed out after {timeout:.0f} s waiting for {what}\n{self.tail()}')

    def call(self, client, request, what: str, timeout: float = 60.0):
        if not client.wait_for_service(timeout_sec=30.0):
            raise SmokeFailure(f'service for {what} unavailable\n{self.tail()}')
        future = client.call_async(request)
        return self.spin_until(lambda: future.done() and future.result(), timeout, what)

    # -- stacks ------------------------------------------------------------------------------------

    def run_studio(self) -> None:
        from lite6_interfaces.msg import StudioState
        from lite6_interfaces.srv import CompileProgram, StudioCommand
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state = {}
        self.node.create_subscription(StudioState, '/studio/state',
                                      lambda msg: state.__setitem__('msg', msg), qos)
        compile_client = self.node.create_client(CompileProgram, '/studio/compile')
        command_client = self.node.create_client(StudioCommand, '/studio/command')

        def current():
            return state.get('msg')

        self.spin_until(lambda: current() and current().state == StudioState.STATE_IDLE
                        and current().controller_fresh and current().joint_states_fresh
                        and current().gripper_ready, self.timeout, 'Studio STATE_IDLE')
        self.step('Studio stack is IDLE with fresh controller and joint states')

        request = CompileProgram.Request(source_code=STUDIO_PROGRAM, use_current_robot_start=True,
                                         request_id=1, auto_load=True)
        response = self.call(compile_client, request, 'compile')
        if not response.success:
            diagnostics = [f'{d.message}' for d in response.diagnostics]
            raise SmokeFailure(f'compile failed: {diagnostics}')
        self.spin_until(lambda: current().state == StudioState.STATE_COMPILED_READY, 30,
                        'STATE_COMPILED_READY')
        self.step(f'compiled {response.total_blocks} blocks, '
                  f'{response.estimated_duration_sec:.2f} s estimated')

        run = self.call(command_client, StudioCommand.Request(command=StudioCommand.Request.CMD_RUN),
                        'CMD_RUN')
        if not run.accepted:
            raise SmokeFailure(f'CMD_RUN rejected: {run.message}')
        self.spin_until(lambda: current().state == StudioState.STATE_RUNNING, 10, 'STATE_RUNNING')
        terminal = (StudioState.STATE_COMPILED_READY, StudioState.STATE_ESTOP, StudioState.STATE_FAULT)
        self.spin_until(lambda: current().state in terminal, 120, 'program completion')
        if current().state != StudioState.STATE_COMPILED_READY:
            raise SmokeFailure(f'program ended in state {current().state}: {current().detail}')
        self.step('program ran to completion (STATE_COMPILED_READY)')

    def run_debug(self) -> None:
        from lite6_interfaces.action import IndustrialMotion
        from lite6_interfaces.msg import SupervisorState
        from rclpy.action import ActionClient
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state = {}
        self.node.create_subscription(SupervisorState, '/supervisor/state',
                                      lambda msg: state.__setitem__('msg', msg), qos)

        def ready():
            msg = state.get('msg')
            return msg and msg.mode == SupervisorState.MODE_NORMAL and msg.motion_allowed \
                and msg.controller_fresh and msg.joint_states_fresh \
                and msg.motion_phase == SupervisorState.MOTION_IDLE

        self.spin_until(ready, self.timeout, 'supervisor MODE_NORMAL')
        self.step('Debugging stack is in MODE_NORMAL with motion allowed')

        client = ActionClient(self.node, IndustrialMotion, 'industrial_motion')
        if not client.wait_for_server(timeout_sec=30.0):
            raise SmokeFailure('industrial_motion action server unavailable')
        goal = IndustrialMotion.Goal(command_type=IndustrialMotion.Goal.MOVEJ,
                                     joint_target=DEBUG_TARGET, velocity_scale=0.9,
                                     acceleration_scale=0.9)
        sent = client.send_goal_async(goal)
        handle = self.spin_until(lambda: sent.done() and sent.result(), 30, 'goal acceptance')
        if not handle.accepted:
            raise SmokeFailure('MoveJ goal rejected')
        result = handle.get_result_async()
        outcome = self.spin_until(lambda: result.done() and result.result(), 90, 'MoveJ result')
        if outcome.result.error_code != IndustrialMotion.Result.SUCCESS:
            raise SmokeFailure(f'MoveJ failed: {outcome.result.error_code} '
                               f'{outcome.result.error_string}')
        self.step(f'MoveJ succeeded in {outcome.result.execution_time:.2f} s')

    def check_viewer(self) -> None:
        """The native MuJoCo viewer created its OpenGL window and is still rendering."""
        def started():
            with self.lines_lock:
                return any('Native MuJoCo viewer:' in line for line in self.lines)
        self.spin_until(started, 30, 'the MuJoCo viewer window')
        if not self.session.processes_named('mujoco_viewer'):
            raise SmokeFailure(f'mujoco_viewer is not running\n{self.tail()}')
        with self.lines_lock:
            errors = [line for line in self.lines if 'mujoco_viewer' in line
                      and ('[ERROR]' in line or 'GLFW ' in line or 'process has died' in line)]
        if errors:
            raise SmokeFailure('MuJoCo viewer errors:\n' + '\n'.join(errors[:10]))
        self.step('MuJoCo viewer created its OpenGL window and is still running')

    # -- bundle isolation --------------------------------------------------------------------------

    def foreign_libraries(self) -> dict[str, list[int]]:
        appdir = os.environ['APPDIR']
        excluded = {line.split()[0] for line in
                    (Path(appdir) / 'usr/share' / APP_ID / 'excludelist').read_text().splitlines()
                    if line.strip() and not line.lstrip().startswith('#')}
        mapped: dict[str, set[int]] = {}
        for pid in [os.getpid(), *self.session.members()]:
            try:
                maps = Path(f'/proc/{pid}/maps').read_text()
            except OSError:
                continue
            for line in maps.splitlines():
                fields = line.split(maxsplit=5)
                if len(fields) == 6 and fields[5].startswith('/') and '.so' in Path(fields[5]).name:
                    mapped.setdefault(fields[5], set()).add(pid)
        host = {path for path in mapped if not path.startswith(appdir + '/')}

        def is_excluded(path: str) -> bool:
            # /proc/<pid>/maps shows real file names: libstdc++.so.6.0.33 for soname libstdc++.so.6.
            name = Path(path).name
            return any(name == soname or name.startswith(soname + '.') for soname in excluded)

        # Dependencies of excludelist libraries legitimately come from the host as well.
        allowed = {path for path in host if is_excluded(path)}
        clean_env = {'PATH': '/usr/bin:/bin', 'LC_ALL': 'C'}
        for path in sorted(allowed):
            out = subprocess.run(['ldd', path], env=clean_env, capture_output=True, text=True).stdout
            allowed.update(part.split()[2] for part in out.splitlines()
                           if '=>' in part and len(part.split()) >= 3 and part.split()[2].startswith('/'))
        allowed_real = {os.path.realpath(p) for p in allowed}
        return {path: sorted(pids) for path, pids in mapped.items()
                if path in host and os.path.realpath(path) not in allowed_real
                and '/gconv/' not in path and not Path(path).name.startswith('libnss_')}

    # -- main --------------------------------------------------------------------------------------

    def run(self, strict_bundle: bool) -> dict:
        summary = {'stack': self.stack, 'passed': False}
        try:
            if self.viewer:
                from .display import apply_ui_scale
                summary['ui_scale'] = apply_ui_scale()
                self.step(f'UI scale: {summary["ui_scale"]}')
            self.session.start()
            summary.update(domain=self.session.domain_id, namespace=self.session.namespace)
            self.step(f'launched {self.stack} (ROS domain {self.session.domain_id}, '
                      f'namespace {self.session.namespace})')
            os.environ['ROS_DOMAIN_ID'] = str(self.session.domain_id)
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            rclpy.init()
            self.node = rclpy.create_node('robot_sim_smoke')
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            (self.run_studio if self.stack == 'studio' else self.run_debug)()
            if self.viewer:
                self.check_viewer()

            if strict_bundle:
                leaks = self.foreign_libraries()
                summary['foreign_libraries'] = leaks
                if leaks:
                    raise SmokeFailure('libraries loaded from outside the AppImage:\n' +
                                       '\n'.join(f'  {p} (pids {v})' for p, v in sorted(leaks.items())))
                self.step('all mapped libraries come from the AppImage or the excludelist')

            namespace = self.session.namespace
            if self.stack == 'studio':
                hmi = self.session.processes_named('studio_gui')
                if not hmi:
                    raise SmokeFailure('studio_gui process not found')
                # studio_main maps SIGINT to QApplication.quit(), the same exit path as closing
                # the window. (SIGTERM is caught by rclpy and would leave the Qt window open.)
                os.kill(hmi[0], signal.SIGINT)
                self.step(f'closed the Studio IDE (pid {hmi[0]}); waiting for automatic shutdown')
                deadline = time.monotonic() + 45
                while self.session.poll() is None and time.monotonic() < deadline:
                    time.sleep(0.2)
                if self.session.poll() is None:
                    raise SmokeFailure(f'stack did not shut down after the IDE closed\n{self.tail()}')
                report = self.session.finish()
                self.step(f'stack shut down by itself (launch exit code {report.exit_code})')
            else:
                report = self.session.stop()
                self.step(f'stopped through the session (launch exit code {report.exit_code})')
            summary['report'] = dataclasses.asdict(report)
            if report.terminated_leftovers:
                raise SmokeFailure(f'processes outlived the launch: {report.terminated_leftovers}')
            if not report.clean or namespace_segments(namespace):
                raise SmokeFailure(f'cleanup incomplete: {report}')
            self.step(f'no processes left; removed {len(report.removed_segments)} '
                      'shared-memory segments')
            summary['passed'] = True
        except Exception as failure:  # noqa: BLE001 - every failure ends up in the summary
            summary['error'] = f'{type(failure).__name__}: {failure}'
            print(f'[smoke] FAILED: {summary["error"]}', file=sys.stderr, flush=True)
        finally:
            if self.node is not None:
                import rclpy
                self.node.destroy_node()
                rclpy.try_shutdown()
            if self.session.poll() is None:
                self.session.stop()
            else:
                self.session.finish()
            summary['steps'] = self.steps
            if self.artifacts:
                self.artifacts.mkdir(parents=True, exist_ok=True)
                with self.lines_lock:
                    (self.artifacts / 'launch.log').write_text('\n'.join(self.lines) + '\n')
                (self.artifacts / 'summary.json').write_text(
                    json.dumps(summary, indent=2, default=str) + '\n')
        return summary


def main(argv) -> int:
    parser = argparse.ArgumentParser(prog='Six-Axis-Robot-Sim.AppImage --smoke-test')
    parser.add_argument('stack', choices=('studio', 'debug'))
    parser.add_argument('--strict-bundle', action='store_true',
                        help='fail if a library is loaded from outside the AppImage')
    parser.add_argument('--artifacts', type=Path, help='directory for logs and a JSON summary')
    parser.add_argument('--timeout', type=float, default=180.0, help='boot timeout in seconds')
    parser.add_argument('--viewer', action='store_true',
                        help='also start the MuJoCo viewer and use the real Qt platform '
                             '(needs a display; GPU driver libraries then come from the host, '
                             'so do not combine with --strict-bundle)')
    args = parser.parse_args(argv)
    if args.viewer and args.strict_bundle:
        parser.error('--viewer loads the host GPU driver; it cannot be combined with --strict-bundle')
    summary = Smoke(args.stack, args.artifacts, args.timeout, args.viewer).run(args.strict_bundle)
    print(f'[smoke] {args.stack}: {"PASSED" if summary["passed"] else "FAILED"}', flush=True)
    return 0 if summary['passed'] else 1

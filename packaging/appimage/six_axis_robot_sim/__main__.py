"""Command-line entry point of the Six-Axis Robot Simulator AppImage (started by AppRun)."""

import os
import signal
import sys
import time

from . import APP_NAME, __version__
from .session import STACKS, ForeignBackendError, LaunchOptions, Session, SessionError

USAGE = """\
{name} {version}

Usage:
  Six-Axis-Robot-Sim.AppImage                          open the launcher window
  Six-Axis-Robot-Sim.AppImage studio [--force] [ARGS]  start the Studio version (no launcher)
  Six-Axis-Robot-Sim.AppImage debug  [--force] [ARGS]  start the Debugging version (no launcher)
  Six-Axis-Robot-Sim.AppImage ros2 ...                 run the bundled ros2 command-line tool
  Six-Axis-Robot-Sim.AppImage --selftest               check the bundled runtime on this computer
  Six-Axis-Robot-Sim.AppImage --smoke-test STACK       start STACK headlessly, move the robot, stop
  Six-Axis-Robot-Sim.AppImage --version

Launch arguments (ARGS):
  viewer:=true|false          open the native MuJoCo viewer (default true, 60 FPS)
  viewer_shadow:=true|false   show the cyan shadow robot (default false)
  viewer_shadows:=true|false  render cast shadows (default false)
  gui:=true|false             open the Studio IDE (Studio only, default true)

--force starts even if another robot simulation is running. Set ROS_DOMAIN_ID to choose the
ROS domain; otherwise a random domain in 50..99 is picked and printed.

Windows are scaled to the screen automatically. ROBOT_SIM_UI_SCALE=<number> (1 to 8) forces a
scale factor (2 on a 2560x1440 screen with 125 % desktop scaling); ROBOT_SIM_UI_SCALE=system
keeps the desktop's own Qt scaling.
"""


def run_stack(stack: str, args: list[str]) -> int:
    force = '--force' in args
    try:
        options = LaunchOptions.from_arguments(stack, [a for a in args if a != '--force'])
    except SessionError as error:
        print(f'robot-sim: {error}', file=sys.stderr)
        return 2
    from .display import apply_ui_scale
    ui_scale = apply_ui_scale()
    session = Session(stack, options)
    try:
        session.start(allow_foreign=force)
    except ForeignBackendError as error:
        print(f'robot-sim: {error}\nUse --force to start anyway.', file=sys.stderr)
        return 3
    except SessionError as error:
        print(f'robot-sim: {error}', file=sys.stderr)
        return 3
    print(f'[robot-sim] {session.stack.title} started: ROS domain {session.domain_id}, '
          f'shared-memory namespace {session.namespace}, UI scale {ui_scale}. '
          'Press Ctrl+C to stop.', flush=True)

    def interrupt(*_):
        raise KeyboardInterrupt
    # SIGINT explicitly as well: a parent shell may have started us with SIGINT ignored
    # (background jobs of non-interactive shells), and Python keeps an inherited SIG_IGN.
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupt)
    try:
        while session.poll() is None:
            time.sleep(0.2)
    except KeyboardInterrupt:
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(signum, signal.SIG_IGN)
        print('\n[robot-sim] Stopping…', flush=True)
        report = session.stop()
    else:
        report = session.finish()
    if report.terminated_leftovers:
        print(f'[robot-sim] Terminated {len(report.terminated_leftovers)} leftover processes')
    if not report.clean:
        print(f'[robot-sim] WARNING: cleanup incomplete: processes {report.remaining_processes}, '
              f'segments {report.remaining_segments}', file=sys.stderr)
        return 1
    print(f'[robot-sim] Stopped; removed {len(report.removed_segments)} shared-memory segments.')
    return 0 if report.user_stopped else (report.exit_code or 0)


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if not argv:
        from .launcher import run
        return run()
    command, rest = argv[0], argv[1:]
    if command in ('-h', '--help', 'help'):
        print(USAGE.format(name=APP_NAME, version=__version__))
        return 0
    if command in ('-V', '--version'):
        print(f'{APP_NAME} {__version__}')
        return 0
    if command == 'ros2':
        os.execvp('ros2', ['ros2', *rest])
    if command == '--selftest':
        from .selftest import run
        return run(rest)
    if command == '--smoke-test':
        from .smoke import main as smoke_main
        return smoke_main(rest)
    if command in STACKS:
        return run_stack(command, rest)
    print(f'robot-sim: unknown command: {command}\n', file=sys.stderr)
    print(USAGE.format(name=APP_NAME, version=__version__), file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())

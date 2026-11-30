"""Scale the simulator's Qt windows to the user's screen.

The launcher, the Studio IDE and the Debugging HMI were laid out on a 2560x1440 screen with 125 %
desktop scaling, i.e. a logical screen of 2048x1152 pixels. Every other screen gets the same
proportions through a per-screen device-pixel ratio of min(width / 2048, height / 1152), where
width and height are the screen's size in device pixels. The ratio is passed to every Qt window as
QT_SCREEN_SCALE_FACTORS: both HMIs enable Qt high-DPI scaling, and this variable overrides the
platform's ratio without touching the HMI code (the Debugging HMI resets QT_SCALE_FACTOR itself).
On the reference desktop the result equals Qt's own ratio, so nothing changes there.

The ratio never goes below 1.0: Qt 5 renders device-pixel ratios under 1 incorrectly (clipped
text, unpainted widgets), so screens smaller than 2048x1152 device pixels use Qt's 100 % size.

ROBOT_SIM_UI_SCALE=<number> (1 to 8) forces a factor; ROBOT_SIM_UI_SCALE=system keeps the
desktop's own Qt scaling.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys

from .session import HOST_PREFIX, SCALING_VARIABLES

REFERENCE_SCREEN = (2048, 1152)   # logical pixels of 2560x1440 at 125 % desktop scaling
FACTOR_LIMITS = (1.0, 4.0)        # Qt 5 cannot render device-pixel ratios below 1
OVERRIDE_VARIABLE = 'ROBOT_SIM_UI_SCALE'


def screen_factor(width: int, height: int) -> float:
    factor = min(width / REFERENCE_SCREEN[0], height / REFERENCE_SCREEN[1])
    return round(min(max(factor, FACTOR_LIMITS[0]), FACTOR_LIMITS[1]), 2)


def probe_screens() -> list[dict]:
    """Name and device-pixel size of every screen, measured in a short-lived helper process.

    Qt reads its scaling variables once, when the application object is created, so the screens
    have to be measured before the launcher (or an HMI) creates its own.
    """
    env = {key: value for key, value in os.environ.items() if key not in SCALING_VARIABLES}
    try:
        result = subprocess.run([sys.executable, '-P', '-m', __name__, '--probe'], env=env,
                                capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired):
        return []
    if result.returncode != 0 or not result.stdout.strip():
        return []
    try:
        return json.loads(result.stdout.strip().splitlines()[-1])
    except json.JSONDecodeError:
        return []


def apply_ui_scale() -> str:
    """Set the Qt scaling environment for this process and every window it starts.

    Returns a short description for logs.
    """
    if os.environ.get('QT_QPA_PLATFORM') in ('offscreen', 'minimal'):
        return 'not applied (no display)'
    override = os.environ.get(OVERRIDE_VARIABLE, '').strip().lower()
    if override == 'system':
        return f'desktop default ({OVERRIDE_VARIABLE}=system)'
    forced = None
    if override:
        try:
            forced = float(override)
        except ValueError:
            forced = None
        if forced is None or not 1.0 <= forced <= 8.0:
            print(f'[robot-sim] ignoring {OVERRIDE_VARIABLE}={override!r} '
                  '(expected a number in [1, 8] or "system")', file=sys.stderr)
            forced = None
    screens = probe_screens()
    if not screens:
        return 'desktop default (screens could not be measured)'
    factors = {screen['name']: forced if forced is not None
               else screen_factor(screen['width'], screen['height']) for screen in screens}
    # Keep the host's values for host programs (see session.host_environment), then take over.
    for var in SCALING_VARIABLES:
        if var in os.environ and f'{HOST_PREFIX}{var}' not in os.environ:
            os.environ[f'{HOST_PREFIX}{var}'] = os.environ[var]
        os.environ.pop(var, None)
    os.environ['QT_SCREEN_SCALE_FACTORS'] = ';'.join(
        f'{name}={factor:g}' for name, factor in factors.items())
    sizes = ', '.join(f'{s["name"]} {s["width"]}x{s["height"]}' for s in screens)
    return f'{os.environ["QT_SCREEN_SCALE_FACTORS"]} ({sizes})'


def _probe() -> int:
    from PyQt5.QtCore import Qt
    from PyQt5.QtGui import QGuiApplication
    # Without high-DPI scaling, QScreen reports device pixels.
    QGuiApplication.setAttribute(Qt.AA_DisableHighDpiScaling, True)
    app = QGuiApplication(['robot-sim-display-probe'])
    print(json.dumps([{'name': screen.name(), 'width': screen.geometry().width(),
                       'height': screen.geometry().height()} for screen in app.screens()]))
    return 0


if __name__ == '__main__' and sys.argv[1:] == ['--probe']:
    sys.exit(_probe())

"""Launcher, session management and self-checks of the Six-Axis Robot Simulator AppImage."""

import os
from pathlib import Path

APP_NAME = 'Six-Axis Robot Simulator'
APP_ID = 'six-axis-robot-sim'


def _read_version() -> str:
    appdir = os.environ.get('APPDIR')
    if appdir:
        try:
            return (Path(appdir) / 'usr/share' / APP_ID / 'VERSION').read_text().strip()
        except OSError:
            pass
    return 'dev'


__version__ = _read_version()

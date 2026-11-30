"""Launcher window of the simulator AppImage: start the Studio or the Debugging version."""

from __future__ import annotations

import enum
import os
import re
import signal
import subprocess
import sys
import threading
from pathlib import Path
from typing import Optional

from PyQt5.QtCore import QSettings, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QFontDatabase, QIcon, QPalette
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QMainWindow, QMessageBox,
    QPlainTextEdit, QPushButton, QSizePolicy, QVBoxLayout, QWidget,
)

from . import APP_ID, APP_NAME, __version__
from .display import apply_ui_scale
from .session import (
    STACKS, ForeignBackendError, LaunchOptions, Session, SessionError, SessionReport,
    host_environment, sweep_stale_segments,
)

ANSI_ESCAPE = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')
READY_MARKER = 'Configured and activated'   # spawner message once ctc_controller is active
SHUTDOWN_MARKER = 'shutting down the simulation'
PROCESS_DIED = re.compile(r'\[ERROR\] \[([^\]]+)\]: process has died')

CARDS = {
    'studio': {
        'accent': '#1f618d',
        'subtitle': 'Trajectory programming IDE',
        'text': 'Write, compile and run .l6 robot programs, with live pause, resume and '
                'single-step execution.',
    },
    'debug': {
        'accent': '#2c3e50',
        'subtitle': 'Interactive debugging HMI',
        'text': 'Manual MoveJ / MoveP / MoveL / MoveC, compliance and drag teaching, gripper, '
                'payload and automated friction identification.',
    },
}
TONES = {'idle': '#94a3b8', 'busy': '#f59e0b', 'ok': '#16a34a', 'error': '#dc2626'}


class State(enum.Enum):
    IDLE = 'idle'
    STARTING = 'starting'
    RUNNING = 'running'
    STOPPING = 'stopping'


def _label(text: str, *, size: Optional[float] = None, bold: bool = False,
           color: Optional[str] = None, wrap: bool = False) -> QLabel:
    label = QLabel(text)
    font = label.font()
    if size:
        font.setPointSizeF(size)
    font.setBold(bold)
    label.setFont(font)
    if color:
        label.setStyleSheet(f'color: {color};')
    label.setWordWrap(wrap)
    return label


class StackCard(QFrame):
    """One selectable simulator version."""

    def __init__(self, key: str, on_launch):
        super().__init__()
        spec = CARDS[key]
        title = STACKS[key].title
        self.setObjectName('card')
        self.setStyleSheet(f"""
            QFrame#card {{
                background: #ffffff; border: 1px solid #d5dbe3; border-radius: 10px;
            }}
            QFrame#accent {{ background: {spec['accent']}; border: none; border-radius: 2px; }}
            QPushButton {{
                background: {spec['accent']}; color: #ffffff; border: none; border-radius: 6px;
                padding: 8px 16px; font-weight: bold;
            }}
            QPushButton:hover {{ background: {QColor(spec['accent']).lighter(125).name()}; }}
            QPushButton:disabled {{ background: #cbd5e1; color: #f8fafc; }}
        """)
        accent = QFrame()
        accent.setObjectName('accent')
        accent.setFixedSize(36, 4)
        self.button = QPushButton(f'Launch {title}')
        self.button.setCursor(Qt.PointingHandCursor)
        self.button.clicked.connect(lambda: on_launch(key))

        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(6)
        layout.addWidget(accent)
        layout.addSpacing(4)
        layout.addWidget(_label(title, size=15, bold=True, color=spec['accent']))
        layout.addWidget(_label(spec['subtitle'], bold=True, color='#334155'))
        layout.addWidget(_label(spec['text'], color='#475569', wrap=True))
        layout.addStretch(1)
        layout.addSpacing(8)
        layout.addWidget(self.button, 0, Qt.AlignLeft)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)


class LauncherWindow(QMainWindow):
    output_received = pyqtSignal(str)
    session_finished = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.setWindowTitle(APP_NAME)
        self.settings = QSettings(APP_ID, 'launcher')
        self.session: Optional[Session] = None
        self.state = State.IDLE
        self.last_log_dir: Optional[str] = None
        self.ui_scale = 'desktop default'
        self._quit_after_stop = False
        self._skip_quit_prompt = False
        self._shutdown_seen = False
        self._died: list[str] = []

        self.output_received.connect(self._append_output)
        self.session_finished.connect(self._on_session_finished)
        self._build()
        self._load_settings()
        self._set_state(State.IDLE)
        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(300)
        self._poll_timer.timeout.connect(self._poll)
        self._poll_timer.start()

    # -- layout ------------------------------------------------------------------------------------

    def _build(self) -> None:
        root = QWidget()
        outer = QVBoxLayout(root)
        outer.setContentsMargins(22, 18, 22, 16)
        outer.setSpacing(12)

        header = QHBoxLayout()
        header.addWidget(_label(APP_NAME, size=18, bold=True, color='#0f172a'))
        header.addStretch(1)
        version = f'v{__version__}' if __version__[:1].isdigit() else __version__
        header.addWidget(_label(version, color='#64748b'), 0, Qt.AlignBottom)
        outer.addLayout(header)
        outer.addWidget(_label(
            'Choose which version to start. Both share the same MuJoCo simulation and '
            'controller, so only one can run at a time.', color='#475569', wrap=True))

        cards = QHBoxLayout()
        cards.setSpacing(14)
        self.cards = {key: StackCard(key, self._launch) for key in STACKS}
        for card in self.cards.values():
            cards.addWidget(card, 1)
        outer.addLayout(cards, 1)

        options = QFrame()
        options.setObjectName('options')
        options.setStyleSheet('QFrame#options { background: #eef2f6; border-radius: 8px; }')
        grid = QGridLayout(options)
        grid.setContentsMargins(14, 10, 14, 10)
        grid.setHorizontalSpacing(18)
        grid.setVerticalSpacing(6)
        self.viewer = QCheckBox('3D viewer window')
        self.shadow_robot = QCheckBox('Shadow robot (reference pose)')
        self.cast_shadows = QCheckBox('Cast shadows')
        self.viewer.toggled.connect(self._update_option_states)
        grid.addWidget(_label('Viewer', bold=True, color='#334155'), 0, 0)
        grid.addWidget(self.viewer, 0, 1)
        grid.addWidget(self.shadow_robot, 0, 2)
        grid.addWidget(self.cast_shadows, 0, 3)
        grid.setColumnStretch(4, 1)
        outer.addWidget(options)

        status = QHBoxLayout()
        status.setSpacing(8)
        self.status_dot = QLabel()
        self.status_dot.setFixedSize(10, 10)
        self.status_text = _label('', color='#1e293b')
        self.stop_button = QPushButton('Stop')
        self.stop_button.setStyleSheet(
            'QPushButton { background: #ffffff; color: #b91c1c; border: 1px solid #fca5a5; '
            'border-radius: 6px; padding: 5px 14px; font-weight: bold; }'
            'QPushButton:hover { background: #fef2f2; }'
            'QPushButton:disabled { color: #94a3b8; border-color: #e2e8f0; }')
        self.stop_button.clicked.connect(self._stop)
        self.log_button = QPushButton('Show log')
        self.log_button.setCheckable(True)
        self.log_button.setFlat(True)
        self.log_button.setStyleSheet('QPushButton { color: #1f618d; padding: 5px 8px; }')
        self.log_button.toggled.connect(self._toggle_log)
        status.addWidget(self.status_dot)
        status.addWidget(self.status_text, 1)
        status.addWidget(self.stop_button)
        status.addWidget(self.log_button)
        outer.addLayout(status)

        self.log_panel = QWidget()
        log_layout = QVBoxLayout(self.log_panel)
        log_layout.setContentsMargins(0, 0, 0, 0)
        log_layout.setSpacing(6)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(5000)
        self.log_view.setMinimumHeight(200)
        mono = QFontDatabase.systemFont(QFontDatabase.FixedFont)
        mono.setStyleHint(QFont.Monospace)
        mono.setPointSizeF(max(8.0, mono.pointSizeF() - 1))
        self.log_view.setFont(mono)
        self.log_view.setStyleSheet(
            'QPlainTextEdit { background: #0f172a; color: #e2e8f0; border-radius: 6px; '
            'padding: 6px; }')
        open_logs = QPushButton('Open log folder')
        open_logs.clicked.connect(self._open_log_folder)
        log_footer = QHBoxLayout()
        log_footer.addWidget(_label('ROS logs are kept in ~/.ros/log.', color='#64748b'))
        log_footer.addStretch(1)
        log_footer.addWidget(open_logs)
        log_layout.addWidget(self.log_view)
        log_layout.addLayout(log_footer)
        self.log_panel.setVisible(False)
        outer.addWidget(self.log_panel)

        self.setCentralWidget(root)
        self.setMinimumWidth(660)
        icon = Path(os.environ.get('APPDIR', '/nonexistent')) / f'{APP_ID}.png'
        if icon.is_file():
            self.setWindowIcon(QIcon(str(icon)))

    # -- settings ----------------------------------------------------------------------------------

    def _load_settings(self) -> None:
        def flag(name: str, default: bool) -> bool:
            return str(self.settings.value(name, default)).lower() in ('true', '1')
        self.viewer.setChecked(flag('viewer', True))
        self.shadow_robot.setChecked(flag('viewer_shadow', False))
        self.cast_shadows.setChecked(flag('viewer_shadows', False))
        self._update_option_states()

    def _save_settings(self) -> None:
        self.settings.setValue('viewer', self.viewer.isChecked())
        self.settings.setValue('viewer_shadow', self.shadow_robot.isChecked())
        self.settings.setValue('viewer_shadows', self.cast_shadows.isChecked())
        self.settings.sync()

    def _options(self) -> LaunchOptions:
        return LaunchOptions(viewer=self.viewer.isChecked(),
                             viewer_shadow=self.shadow_robot.isChecked(),
                             viewer_shadows=self.cast_shadows.isChecked(), gui=True)

    # -- state -------------------------------------------------------------------------------------

    def _update_option_states(self) -> None:
        editable = self.state is State.IDLE
        self.viewer.setEnabled(editable)
        for widget in (self.shadow_robot, self.cast_shadows):
            widget.setEnabled(editable and self.viewer.isChecked())

    def _set_state(self, state: State, text: Optional[str] = None,
                   tone: Optional[str] = None) -> None:
        self.state = state
        title = self.session.stack.title if self.session else ''
        defaults = {
            State.IDLE: ('Ready', 'idle'),
            State.STARTING: (f'Starting {title}…', 'busy'),
            State.RUNNING: (f'Running: {title}  ·  ROS domain '
                            f'{self.session.domain_id if self.session else "?"}', 'ok'),
            State.STOPPING: ('Stopping…', 'busy'),
        }
        default_text, default_tone = defaults[state]
        self.status_text.setText(text or default_text)
        color = TONES[tone or default_tone]
        self.status_dot.setStyleSheet(f'background: {color}; border-radius: 5px;')
        for card in self.cards.values():
            card.button.setEnabled(state is State.IDLE)
        self.stop_button.setVisible(state in (State.STARTING, State.RUNNING, State.STOPPING))
        self.stop_button.setEnabled(state in (State.STARTING, State.RUNNING))
        self._update_option_states()

    def _toggle_log(self, visible: bool) -> None:
        self.log_panel.setVisible(visible)
        self.log_button.setText('Hide log' if visible else 'Show log')
        self.adjustSize()

    # -- session control ---------------------------------------------------------------------------

    def _launch(self, key: str) -> None:
        if self.state is not State.IDLE:
            return
        self._save_settings()
        session = Session(key, self._options(), on_output=self.output_received.emit)
        try:
            try:
                session.start()
            except ForeignBackendError as error:
                answer = QMessageBox.warning(
                    self, 'Simulation already running',
                    f'{error}\n\nRunning two simulations at once slows down the 10 kHz physics '
                    'and can trigger watchdog E-STOPs.\n\nLaunch anyway?',
                    QMessageBox.Yes | QMessageBox.Cancel, QMessageBox.Cancel)
                if answer != QMessageBox.Yes:
                    return
                session.start(allow_foreign=True)
        except (SessionError, OSError) as error:
            QMessageBox.critical(self, 'Cannot start the simulation', str(error))
            return
        self.session = session
        self._shutdown_seen = False
        self._died = []
        self.log_view.clear()
        self._log_info(f'Starting {session.stack.title}: ROS domain {session.domain_id}, '
                       f'shared-memory namespace {session.namespace}')
        self._log_info(f'UI scale: {self.ui_scale}')
        self._set_state(State.STARTING)

    def _stop(self) -> None:
        if self.session is None or self.state not in (State.STARTING, State.RUNNING):
            return
        self._set_state(State.STOPPING)
        self._finish_in_background(stop=True)

    def _poll(self) -> None:
        if (self.session is not None and self.state in (State.STARTING, State.RUNNING)
                and self.session.poll() is not None):
            self._set_state(State.STOPPING, 'Closing…')
            self._finish_in_background(stop=False)

    def _finish_in_background(self, stop: bool) -> None:
        session = self.session

        def work():
            report = session.stop() if stop else session.finish()
            self.session_finished.emit(report)
        threading.Thread(target=work, name='robot-sim-session-stop', daemon=True).start()

    def _on_session_finished(self, report: SessionReport) -> None:
        title = self.session.stack.title if self.session else 'Simulation'
        if self.session is not None and self.session.log_dir:
            self.last_log_dir = self.session.log_dir
        if report.terminated_leftovers:
            self._log_info(f'Terminated {len(report.terminated_leftovers)} leftover processes')
        if report.removed_segments:
            self._log_info(f'Removed {len(report.removed_segments)} shared-memory segments')
        if not report.clean:
            self._log_info(f'WARNING: cleanup incomplete: processes {report.remaining_processes}, '
                           f'segments {report.remaining_segments}')
        failed = not report.user_stopped and (self._died or report.exit_code not in (0, None))
        self.session = None
        if failed:
            detail = f'{", ".join(self._died)} stopped unexpectedly' if self._died else \
                f'exited with code {report.exit_code}'
            self._set_state(State.IDLE, f'{title} {detail} — see the log', 'error')
            self.log_button.setChecked(True)
        else:
            self._set_state(State.IDLE, f'{title} closed. Ready.')
        if self._quit_after_stop:
            self.close()

    # -- output ------------------------------------------------------------------------------------

    def _log_info(self, text: str) -> None:
        self.log_view.appendPlainText(f'[launcher] {text}')

    def _append_output(self, line: str) -> None:
        line = ANSI_ESCAPE.sub('', line)
        self.log_view.appendPlainText(line)
        if SHUTDOWN_MARKER in line:
            self._shutdown_seen = True
        match = PROCESS_DIED.search(line)
        if match and not self._shutdown_seen and self.state is not State.STOPPING:
            self._died.append(match.group(1))
        if self.state is State.STARTING and READY_MARKER in line:
            self._set_state(State.RUNNING)

    def _open_log_folder(self) -> None:
        folder = (self.session.log_dir if self.session and self.session.log_dir else None) \
            or self.last_log_dir or str(Path.home() / '.ros' / 'log')
        try:
            subprocess.Popen(['xdg-open', folder], env=host_environment(),
                             stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL, start_new_session=True)
        except OSError as error:
            QMessageBox.information(self, 'Log folder', f'{folder}\n\n({error})')

    # -- quitting ----------------------------------------------------------------------------------

    def request_quit(self) -> None:
        """Quit without asking (signals from the desktop session or the terminal)."""
        self._skip_quit_prompt = True
        self.close()

    def closeEvent(self, event) -> None:  # noqa: N802 (Qt API)
        if self.state is State.IDLE:
            self._save_settings()
            event.accept()
            return
        event.ignore()
        if self._quit_after_stop:
            return
        if not self._skip_quit_prompt:
            answer = QMessageBox.question(
                self, f'Quit {APP_NAME}', 'A simulation is running. Stop it and quit?',
                QMessageBox.Yes | QMessageBox.No, QMessageBox.Yes)
            if answer != QMessageBox.Yes:
                return
        self._quit_after_stop = True
        if self.state in (State.STARTING, State.RUNNING):
            self._stop()


def apply_palette(app: QApplication) -> None:
    """Light Fusion palette, matching the Studio IDE, independent of the desktop theme."""
    app.setStyle('Fusion')
    palette = QPalette()
    for role, color in (
            (QPalette.Window, '#f3f5f8'), (QPalette.WindowText, '#0f172a'),
            (QPalette.Base, '#ffffff'), (QPalette.AlternateBase, '#f8fafc'),
            (QPalette.ToolTipBase, '#ffffff'), (QPalette.ToolTipText, '#0f172a'),
            (QPalette.Text, '#0f172a'), (QPalette.Button, '#ffffff'),
            (QPalette.ButtonText, '#1e293b'), (QPalette.Highlight, '#dbeafe'),
            (QPalette.HighlightedText, '#1e3a8a')):
        palette.setColor(role, QColor(color))
    palette.setColor(QPalette.Disabled, QPalette.Text, QColor('#94a3b8'))
    palette.setColor(QPalette.Disabled, QPalette.ButtonText, QColor('#94a3b8'))
    palette.setColor(QPalette.Disabled, QPalette.WindowText, QColor('#94a3b8'))
    app.setPalette(palette)


def create_application(argv=None) -> QApplication:
    # Same high-DPI settings as the HMIs, so display.apply_ui_scale() affects all windows alike.
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    QApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QApplication(list(argv or sys.argv[:1]))
    app.setApplicationName(APP_NAME)
    app.setDesktopFileName(APP_ID)
    font = QFont(app.font())
    font.setPointSizeF(10)
    app.setFont(font)
    apply_palette(app)
    return app


def run() -> int:
    sweep_stale_segments()       # leftovers of sessions whose launcher was killed
    ui_scale = apply_ui_scale()  # before the QApplication exists; inherited by both HMIs
    app = create_application()
    window = LauncherWindow()
    window.ui_scale = ui_scale
    window.show()
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, lambda *_: QTimer.singleShot(0, window.request_quit))
    # Give the Python interpreter a chance to run signal handlers while Qt's loop is idle.
    heartbeat = QTimer()
    heartbeat.timeout.connect(lambda: None)
    heartbeat.start(250)
    return app.exec_()

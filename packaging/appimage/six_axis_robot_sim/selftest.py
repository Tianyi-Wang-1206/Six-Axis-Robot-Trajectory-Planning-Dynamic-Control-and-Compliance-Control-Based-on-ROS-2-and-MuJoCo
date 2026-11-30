"""Check that the bundled runtime is complete and isolated from the host (--selftest)."""

from __future__ import annotations

import ctypes
import importlib
import os
import shutil
import subprocess
import sys
import traceback
import xml.etree.ElementTree as ET
from pathlib import Path

from . import APP_NAME

# Package, module, executable and library names below are defined by the code under src/.
WORKSPACE_PACKAGES = (
    'lite6_interfaces', 'lite6_description', 'lite6_kinematics', 'lite6_hardware',
    'lite6_controllers', 'lite6_studio_planner', 'lite6_planner', 'lite6_hmi',
    'lite6_studio_hmi', 'lite6_bringup',
)
MODULES = (
    'rclpy', 'rclpy.action', 'launch', 'launch_ros', 'ros2launch.api', 'controller_manager.spawner',
    'numpy', 'scipy.optimize', 'yaml', 'pinocchio', 'coal',
    'PyQt5.QtCore', 'PyQt5.QtGui', 'PyQt5.QtWidgets',
    'lite6_interfaces.msg', 'lite6_interfaces.srv', 'lite6_interfaces.action',
    'lite6_shm_client', 'lite6_motion_contract',
    'lite6_hmi.gui_main', 'lite6_hmi.supervisor_worker', 'lite6_hmi.compliance_tab',
    'lite6_hmi.sysid_engine', 'lite6_hmi.teaching_recording',
    'lite6_studio_hmi.studio_main', 'lite6_studio_hmi.studio_window',
    'lite6_studio_hmi.studio_ros_client', 'lite6_studio_hmi.code_editor',
    'lite6_studio_hmi.dsl_examples', 'six_axis_robot_sim.launcher', 'six_axis_robot_sim.display',
)
EXECUTABLES = (
    ('controller_manager', 'ros2_control_node'), ('controller_manager', 'spawner'),
    ('lite6_hardware', 'mujoco_viewer'), ('lite6_hardware', 'robot_description_publisher'),
    ('lite6_planner', 'lite6_planner_node'), ('lite6_studio_planner', 'lite6_studio_planner_node'),
    ('lite6_hmi', 'gui_main'), ('lite6_studio_hmi', 'studio_gui'),
)
LIBRARIES = (
    ('lite6_hardware', 'libmujoco.so.3.9.0'), ('lite6_hardware', 'liblite6_hardware.so'),
    ('lite6_controllers', 'liblite6_controllers.so'), ('lite6_kinematics', 'libkinematics_engine.so'),
    ('lite6_studio_planner', 'libstudio_planner_core.so'), ('lite6_interfaces', 'liblite6_shm_bridge.so'),
    ('lite6_interfaces', 'liblite6_interfaces__rosidl_typesupport_fastrtps_cpp.so'),
    ('lite6_interfaces', 'liblite6_interfaces__rosidl_typesupport_introspection_cpp.so'),
    ('rmw_fastrtps_cpp', 'librmw_fastrtps_cpp.so'),
)
QT_PLUGINS = ('platforms/libqxcb.so', 'platforms/libqoffscreen.so')

_checks = []


def check(name):
    def register(function):
        _checks.append((name, function))
        return function
    return register


def _appdir() -> Path:
    return Path(os.environ['APPDIR']).resolve()


def _inside(path, root: Path) -> bool:
    resolved = Path(path).resolve()
    return resolved == root or root in resolved.parents


@check('Python runtime is confined to the AppImage')
def _python_confined():
    appdir = _appdir()
    assert _inside(sys.prefix, appdir), f'sys.prefix is {sys.prefix}'
    outside = [p for p in sys.path if p and os.path.exists(p) and not _inside(p, appdir)]
    assert not outside, f'sys.path entries outside the AppImage: {outside}'
    for var in ('AMENT_PREFIX_PATH', 'PYTHONPATH'):
        foreign = [p for p in os.environ.get(var, '').split(':') if p and not _inside(p, appdir)]
        assert not foreign, f'{var} contains {foreign}'
    # ROS console scripts start with "#!/usr/bin/env python3"; it must find the bundled Python.
    out = subprocess.run(['/usr/bin/env', 'python3', '-c', 'import sys; print(sys.prefix)'],
                         check=True, capture_output=True, text=True).stdout.strip()
    assert _inside(out, appdir), f'"/usr/bin/env python3" runs {out}'
    ros2 = shutil.which('ros2')
    assert ros2 and _inside(ros2, appdir), f'ros2 resolves to {ros2}'


@check('Python modules import')
def _modules():
    failed = []
    for name in MODULES:
        try:
            importlib.import_module(name)
        except Exception as error:  # noqa: BLE001 - report every failure
            failed.append(f'{name}: {type(error).__name__}: {error}')
    assert not failed, '\n'.join(failed)


@check('ROS packages, executables and plugins are registered')
def _ament_index():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from ament_index_python.resources import get_resource
    appdir = _appdir()
    for package in (*WORKSPACE_PACKAGES, 'controller_manager', 'rmw_fastrtps_cpp'):
        assert _inside(get_package_share_directory(package), appdir), package
    for package, executable in EXECUTABLES:
        path = Path(get_package_prefix(package)) / 'lib' / package / executable
        assert path.is_file() and os.access(path, os.X_OK), f'missing executable {path}'
    for resource, package in (('hardware_interface__pluginlib__plugin', 'lite6_hardware'),
                              ('controller_interface__pluginlib__plugin', 'lite6_controllers')):
        content, prefix = get_resource(resource, package)
        xml = Path(prefix) / content.strip()
        for library in ET.parse(xml).getroot().iter('library'):
            assert (Path(prefix) / 'lib' / f'lib{library.get("path")}.so').is_file(), library.get('path')


@check('Native libraries and Qt platform plugins load')
def _libraries():
    from ament_index_python.packages import get_package_prefix
    failed = []
    paths = [Path(get_package_prefix(pkg)) / 'lib' / name for pkg, name in LIBRARIES]
    paths += [Path(os.environ['QT_PLUGIN_PATH']) / plugin for plugin in QT_PLUGINS]
    for path in paths:
        try:
            ctypes.CDLL(str(path), mode=os.RTLD_NOW | os.RTLD_LOCAL)
        except OSError as error:
            failed.append(str(error))
    assert not failed, '\n'.join(failed)


@check('MuJoCo loads the simulation scene')
def _mujoco():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    mujoco = ctypes.CDLL(str(Path(get_package_prefix('lite6_hardware')) / 'lib/libmujoco.so.3.9.0'))
    mujoco.mj_loadXML.restype = ctypes.c_void_p
    mujoco.mj_loadXML.argtypes = [ctypes.c_char_p, ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
    mujoco.mj_deleteModel.argtypes = [ctypes.c_void_p]
    scene = Path(get_package_share_directory('lite6_description')) / 'mujoco/scene.xml'
    error = ctypes.create_string_buffer(1000)
    model = mujoco.mj_loadXML(str(scene).encode(), None, error, len(error))
    assert model, error.value.decode(errors='replace')
    mujoco.mj_deleteModel(model)


@check('Pinocchio loads the robot model')
def _pinocchio():
    import pinocchio
    from ament_index_python.packages import get_package_share_directory
    urdf = Path(get_package_share_directory('lite6_description')) / 'urdf/lite6.urdf'
    model = pinocchio.buildModelFromUrdf(str(urdf))
    assert model.nq >= 6, f'unexpected model with nq={model.nq}'


@check('Launcher window renders')
def _launcher_window():
    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        os.environ['QT_QPA_PLATFORM'] = 'offscreen'
    from PyQt5.QtWidgets import QApplication
    from .launcher import LauncherWindow, create_application
    app = QApplication.instance() or create_application(['robot-sim-selftest'])
    window = LauncherWindow()
    window.show()
    app.processEvents()
    assert not window.grab().isNull(), 'empty window image'
    window._poll_timer.stop()
    window.close()
    app.processEvents()


def run(args) -> int:
    print(f'{APP_NAME} self-test ({os.environ.get("APPDIR", "?")})')
    failures = 0
    for name, function in _checks:
        try:
            function()
        except Exception as error:  # noqa: BLE001 - report every failure
            failures += 1
            detail = str(error) or traceback.format_exc(limit=3)
            print(f'  FAIL  {name}')
            for line in detail.splitlines():
                print(f'        {line}')
        else:
            print(f'  ok    {name}')
    print('All checks passed.' if not failures else f'{failures} check(s) failed.')
    return 1 if failures else 0

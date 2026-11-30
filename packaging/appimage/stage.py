#!/usr/bin/env python3
"""Assemble the simulator AppDir inside the builder container (see container_build.sh).

Starting point: the shipped packages, built by colcon into <appdir>/opt/six-axis-robot-sim. This script adds
the pruned ROS 2 Jazzy runtime, the Python interpreter and modules, the Qt platform plugins and
every remaining shared-library dependency. Afterwards the AppImage relies on the host only for
the libraries on the AppImage excludelist (glibc, OpenGL, X11, fonts, ...).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
TRIPLET = 'x86_64-linux-gnu'
PYTHON = f'python{sys.version_info[0]}.{sys.version_info[1]}'
ROS = Path('/opt/ros/jazzy')
SYSTEM_STDLIB = Path('/usr/lib') / PYTHON
SYSTEM_DIST = Path('/usr/lib/python3/dist-packages')
SYSTEM_QT_PLUGINS = Path('/usr/lib') / TRIPLET / 'qt5/plugins'

# Runtime entry points that no shipped package.xml declares: the default RMW (loaded by name),
# the launch CLI used by the launcher, and the PyQt5 parts used by the HMIs.
EXTRA_ROOTS = (
    'ros-jazzy-rmw-fastrtps-cpp', 'ros-jazzy-ros2launch', 'ros-jazzy-launch-ros',
    'ros-jazzy-controller-manager', 'python3-pyqt5', 'python3-pyqt5.sip',
)

# Build, code-generation and lint tooling. Dependency traversal stops at these packages. If
# something at runtime still needed one of them, the ELF closure or the smoke test fails.
DROPPED_ROS_PACKAGES = re.compile(r'^ros-jazzy-(?:' + '|'.join((
    r'ament-cmake.*', r'ament-lint.*',
    r'ament-(?:clang-format|clang-tidy|copyright|cppcheck|cpplint|flake8|mypy|pclint|pep257'
    r'|pycodestyle|pyflakes|uncrustify|xmllint)',
    r'(?:gtest|gmock|google-benchmark|mimick|uncrustify)-vendor',
    r'performance-test-fixture', r'launch-testing.*',
    r'rosidl-(?:cli|cmake|default-generators|generator-c|generator-cpp|generator-dds-idl'
    r'|generator-rs|generator-type-description)',
)) + r')$')

# Only the Qt modules the HMIs and the launcher import; the others would pull in QtNetwork,
# QtDesigner, QtHelp, ... through the ELF closure.
PYQT5_KEEP = re.compile(r'^(?:__init__\.py|py\.typed|sip\.cpython-.*\.so|Qt(?:Core|Gui|Widgets)\.abi3\.so)$')

STDLIB_PRUNE_DIRS = {
    'test', 'idlelib', 'tkinter', 'turtledemo', 'ensurepip', 'lib2to3', '__pycache__',
    'dist-packages', 'site-packages', f'config-{sys.version_info[0]}.{sys.version_info[1]}-{TRIPLET}',
}
STDLIB_PRUNE_FILES = re.compile(r'^(?:sitecustomize\.py|turtle\.py|_tkinter\..*\.so)$')
DIST_PRUNE_DIRS = {'__pycache__', 'tests', 'include'}

QT_PLUGINS_REQUIRED = ('platforms/libqxcb.so', 'platforms/libqoffscreen.so')
QT_PLUGINS_OPTIONAL = (
    'platforms/libqminimal.so',
    'xcbglintegrations/libqxcb-glx-integration.so',
    'xcbglintegrations/libqxcb-egl-integration.so',
    'imageformats/libqgif.so', 'imageformats/libqico.so', 'imageformats/libqjpeg.so',
    'platforminputcontexts/libcomposeplatforminputcontextplugin.so',
    'platforminputcontexts/libibusplatforminputcontextplugin.so',
)

# GLFW (MuJoCo viewer) loads these X11 extension libraries with dlopen(), so ldd cannot see them.
DLOPEN_LIBRARIES = (
    'libXcursor.so.1', 'libXrandr.so.2', 'libXinerama.so.1', 'libXi.so.6', 'libXxf86vm.so.1',
    'libXrender.so.1', 'libXext.so.6', 'libXfixes.so.3',
)

ENV_VARS = ('AMENT_PREFIX_PATH', 'LD_LIBRARY_PATH', 'PATH', 'PYTHONPATH')
COLCON_SETUP_FILES = re.compile(
    r'^(?:(?:local_)?setup\.(?:bash|sh|zsh|ps1)|_local_setup_util_(?:sh|ps1)\.py|COLCON_IGNORE'
    r'|\.colcon_install_layout)$')


def log(message: str) -> None:
    print(f'[stage] {message}', flush=True)


def run(cmd, **kwargs) -> str:
    return subprocess.run(cmd, check=True, text=True, capture_output=True, **kwargs).stdout


def is_elf(path: Path) -> bool:
    if path.is_symlink() or not path.is_file():
        return False
    with path.open('rb') as stream:
        return stream.read(4) == b'\x7fELF'


def inside(path: Path, root: Path) -> bool:
    return path == root or root in path.parents


def origin_path(target: Path, base: Path) -> str:
    rel = os.path.relpath(target, base)
    return '$ORIGIN' if rel == '.' else f'$ORIGIN/{rel}'


def read_rpath(path: Path) -> str:
    result = subprocess.run(['patchelf', '--print-rpath', str(path)], text=True, capture_output=True)
    return result.stdout.strip() if result.returncode == 0 else ''


def du(path: Path) -> int:
    total = 0
    for root, _, files in os.walk(path):
        for name in files:
            file = Path(root, name)
            if not file.is_symlink():
                total += file.stat().st_size
    return total


class PackageDatabase:
    """Installed Debian packages with their dependency alternatives and virtual provisions."""

    def __init__(self):
        fmt = '${db:Status-Abbrev}\t${Package}\t${Version}\t${Provides}\t${Pre-Depends}, ${Depends}\n'
        self.version: dict[str, str] = {}
        self.depends: dict[str, list[list[str]]] = {}
        self.provides: dict[str, list[str]] = {}
        for line in run(['dpkg-query', '-W', '-f', fmt]).splitlines():
            status, name, version, provides, depends = line.split('\t')
            if not status.startswith('ii'):
                continue
            self.version[name] = version
            self.depends[name] = [
                [alt.strip().split()[0].split(':')[0] for alt in group.split('|') if alt.strip()]
                for group in depends.split(',') if group.strip()]
            for item in provides.split(','):
                if item.strip():
                    self.provides.setdefault(item.strip().split()[0], []).append(name)

    def resolve(self, name: str) -> str | None:
        if name in self.version:
            return name
        return next(iter(self.provides.get(name, [])), None)

    def dependencies(self, name: str):
        for group in self.depends.get(name, []):
            resolved = next((r for r in map(self.resolve, group) if r), None)
            if resolved:
                yield resolved

    def files(self, name: str) -> list[Path]:
        return [Path(line) for line in run(['dpkg-query', '-L', name]).splitlines() if line]


class Stager:
    def __init__(self, args):
        self.args = args
        self.appdir = Path(args.appdir).resolve()
        self.repo = Path(args.repo).resolve()
        self.overlay = self.appdir / 'opt/six-axis-robot-sim'
        self.ros = self.appdir / 'opt/ros/jazzy'
        self.usr = self.appdir / 'usr'
        self.usrlib = self.usr / 'lib' / TRIPLET
        self.share = self.usr / 'share/six-axis-robot-sim'
        self.excluded = {
            line.split()[0] for line in (HERE / 'excludelist').read_text().splitlines()
            if line.strip() and not line.lstrip().startswith('#')}
        self.db = PackageDatabase()
        self.ros_packages: set[str] = set()
        self.python_packages: set[str] = set()
        self.dropped: set[str] = set()
        # AppDir file -> system file it was copied from (for package attribution).
        self.origins: dict[Path, Path] = {}
        self.host_sonames: dict[str, set[str]] = {}
        self.problems: list[str] = []

    # -- helpers -------------------------------------------------------------------------------

    def copy(self, src: Path, dst: Path, root: Path) -> None:
        """Copy one file or symlink; symlinks that leave `root` are materialized."""
        if dst.exists() or dst.is_symlink():
            return
        dst.parent.mkdir(parents=True, exist_ok=True)
        if src.is_symlink():
            target = os.readlink(src)
            resolved = (src.parent / target).resolve()
            if not os.path.isabs(target) and inside(resolved, root):
                os.symlink(target, dst)
            elif resolved.is_file():
                shutil.copy2(resolved, dst)
                self.origins[dst] = resolved
        elif src.is_file():
            shutil.copy2(src, dst)
            self.origins[dst] = src

    # -- steps ---------------------------------------------------------------------------------

    def clean_install_tree(self) -> None:
        for entry in self.overlay.iterdir():
            if COLCON_SETUP_FILES.match(entry.name):
                entry.unlink()
        for pattern in ('include', 'lib/cmake', 'share/*/cmake'):
            for path in self.overlay.glob(pattern):
                shutil.rmtree(path)
        for path in self.overlay.rglob('*.a'):
            path.unlink()

    def copy_mujoco(self) -> None:
        mujoco = self.repo / 'mujoco-3.9.0'
        shutil.copy2(mujoco / 'lib/libmujoco.so.3.9.0', self.overlay / 'lib/libmujoco.so.3.9.0')
        licenses = self.usr / 'share/licenses'
        (licenses / 'mujoco').mkdir(parents=True, exist_ok=True)
        for name in ('LICENSE', 'THIRD_PARTY_NOTICES'):
            shutil.copy2(mujoco / name, licenses / 'mujoco' / name)

    def resolve_closure(self) -> None:
        roots = [line.strip() for line in Path(self.args.roots).read_text().splitlines() if line.strip()]
        stack = [*roots, *EXTRA_ROOTS]
        seen: set[str] = set()
        while stack:
            name = self.db.resolve(stack.pop())
            if not name or name in seen:
                continue
            seen.add(name)
            if name.startswith('ros-jazzy-'):
                if DROPPED_ROS_PACKAGES.match(name):
                    self.dropped.add(name)
                    continue
                self.ros_packages.add(name)
            elif name == 'python3' or name.startswith('python3-'):
                self.python_packages.add(name)
            else:
                # Native packages: their shared libraries are collected by the ELF closure.
                continue
            stack.extend(self.db.dependencies(name))
        log(f'{len(self.ros_packages)} ROS packages, {len(self.python_packages)} Python packages, '
            f'{len(self.dropped)} tooling packages dropped')

    def copy_ros(self) -> None:
        def keep(rel: Path) -> bool:
            parts = rel.parts
            if 'include' in parts or 'pkgconfig' in parts or '__pycache__' in parts:
                return False
            if 'cmake' in parts and 'site-packages' not in parts:
                return False
            return rel.suffix not in ('.a', '.pyc')

        for package in sorted(self.ros_packages):
            for src in self.db.files(package):
                if not inside(src, ROS) or src == ROS or src.is_dir() and not src.is_symlink():
                    continue
                rel = src.relative_to(ROS)
                if keep(rel):
                    self.copy(src, self.ros / rel, ROS)

    def copy_python(self) -> None:
        bindir = self.usr / 'bin'
        bindir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(f'/usr/bin/{PYTHON}', bindir / PYTHON)
        self.origins[bindir / PYTHON] = Path(f'/usr/bin/{PYTHON}')
        os.symlink(PYTHON, bindir / 'python3')

        stdlib = self.usr / 'lib' / PYTHON
        for root, dirs, files in os.walk(SYSTEM_STDLIB):
            dirs[:] = [d for d in dirs if d not in STDLIB_PRUNE_DIRS]
            for name in files:
                if not STDLIB_PRUNE_FILES.match(name) and not name.endswith('.pyc'):
                    src = Path(root, name)
                    self.copy(src, stdlib / src.relative_to(SYSTEM_STDLIB), SYSTEM_STDLIB)

        dist = self.usr / 'lib/python3/dist-packages'
        for package in sorted(self.python_packages):
            for src in self.db.files(package):
                if not inside(src, SYSTEM_DIST) or src.is_dir() and not src.is_symlink():
                    continue
                rel = src.relative_to(SYSTEM_DIST)
                if DIST_PRUNE_DIRS.intersection(rel.parts[:-1]) or rel.suffix == '.pyc':
                    continue
                if rel.parts[0] == 'PyQt5' and (len(rel.parts) > 2 or not PYQT5_KEEP.match(rel.name)):
                    continue
                self.copy(src, dist / rel, SYSTEM_DIST)

    def copy_qt_plugins(self) -> None:
        target = self.usrlib / 'qt5/plugins'
        for rel in (*QT_PLUGINS_REQUIRED, *QT_PLUGINS_OPTIONAL):
            src = SYSTEM_QT_PLUGINS / rel
            if src.exists():
                self.copy(src, target / rel, SYSTEM_QT_PLUGINS)
            elif rel in QT_PLUGINS_REQUIRED:
                self.problems.append(f'required Qt plugin missing in builder: {src}')
        # Without qt.conf, Qt would also scan the host's compiled-in plugin directory and could
        # load plugins built against a different Qt version.
        (self.usr / 'bin/qt.conf').write_text(
            '[Paths]\nPrefix = ..\nPlugins = lib/x86_64-linux-gnu/qt5/plugins\n')

    def copy_dlopen_libraries(self) -> None:
        for soname in DLOPEN_LIBRARIES:
            src = Path('/usr/lib') / TRIPLET / soname
            if src.exists():
                self.copy(src.resolve(), self.usrlib / soname, Path('/'))
            else:
                self.problems.append(f'dlopen() library missing in builder: {soname}')

    def copy_app_files(self) -> None:
        shutil.copy2(HERE / 'AppRun', self.appdir / 'AppRun')
        (self.appdir / 'AppRun').chmod(0o755)
        shutil.copy2(HERE / 'six-axis-robot-sim.desktop', self.appdir / 'six-axis-robot-sim.desktop')
        icon = self.appdir / 'six-axis-robot-sim.png'
        run(['rsvg-convert', '-w', '256', '-h', '256', '-o', str(icon), str(HERE / 'six-axis-robot-sim.svg')])
        os.symlink('six-axis-robot-sim.png', self.appdir / '.DirIcon')
        icons = self.usr / 'share/icons/hicolor'
        (icons / '256x256/apps').mkdir(parents=True, exist_ok=True)
        shutil.copy2(icon, icons / '256x256/apps/six-axis-robot-sim.png')
        (icons / 'scalable/apps').mkdir(parents=True, exist_ok=True)
        shutil.copy2(HERE / 'six-axis-robot-sim.svg', icons / 'scalable/apps/six-axis-robot-sim.svg')
        (self.usr / 'share/applications').mkdir(parents=True, exist_ok=True)
        shutil.copy2(HERE / 'six-axis-robot-sim.desktop', self.usr / 'share/applications/six-axis-robot-sim.desktop')

        package = self.usr / 'lib/python3/dist-packages/six_axis_robot_sim'
        shutil.copytree(HERE / 'six_axis_robot_sim', package,
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        self.share.mkdir(parents=True, exist_ok=True)
        (self.share / 'VERSION').write_text(self.args.version + '\n')
        shutil.copy2(HERE / 'excludelist', self.share / 'excludelist')

    def generate_environment(self) -> None:
        """Turn the ament/colcon environment hooks of the bundled packages into environment.sh."""
        values: dict[str, list[str]] = {var: [] for var in ENV_VARS}
        processed: set[Path] = set()

        def apply(prefix: Path, dsv: Path) -> None:
            if dsv in processed or not dsv.is_file():
                return
            processed.add(dsv)
            for line in dsv.read_text().splitlines():
                kind, _, rest = line.partition(';')
                if kind == 'source':
                    target = prefix / rest
                    if not inside(target.resolve(), prefix):
                        continue  # e.g. develop hooks pointing into a build directory
                    if target.suffix == '.sh':
                        target = target.with_suffix('.dsv')
                    if target.suffix == '.dsv':
                        apply(prefix, target)
                    continue
                var, _, raw = rest.partition(';')
                if var not in values or not kind.startswith(('prepend', 'append')):
                    continue
                for value in raw.split(';'):
                    if os.path.isabs(value):
                        continue
                    path = (prefix / value) if value else prefix
                    if kind.endswith('-if-exists') and not path.exists():
                        continue
                    rel = '$APPDIR/' + path.relative_to(self.appdir).as_posix()
                    if rel not in values[var]:
                        values[var].append(rel)

        for prefix in (self.overlay, self.ros):
            for dsv in sorted([*prefix.glob('share/*/package.dsv'), *prefix.glob('share/*/local_setup.dsv')]):
                apply(prefix, dsv)
        values['LD_LIBRARY_PATH'].append(f'$APPDIR/usr/lib/{TRIPLET}')
        values['PATH'].insert(0, '$APPDIR/usr/bin')
        lines = ['# Generated by stage.py from the environment hooks of the bundled packages.',
                 '# Sourced by AppRun with APPDIR set.']
        for var in ENV_VARS:
            joined = ':'.join(values[var])
            if var == 'PATH':
                joined += ':${ROBOT_SIM_HOST_PATH:-/usr/local/bin:/usr/bin:/bin}'
            lines.append(f'{var}="{joined}"')
        lines.append('export ' + ' '.join(ENV_VARS))
        self.share.mkdir(parents=True, exist_ok=True)
        (self.share / 'environment.sh').write_text('\n'.join(lines) + '\n')
        self.library_path = [v.replace('$APPDIR', str(self.appdir)) for v in values['LD_LIBRARY_PATH']]
        for var in ENV_VARS:
            log(f'{var}: {len(values[var])} entries')

    def fix_shebangs(self) -> None:
        pattern = re.compile(rb'^#!\s*(?:/usr/bin/env\s+)?/?(?:usr/bin/)?python3(?:\.\d+)?(?:\s.*)?$')
        changed = 0
        for path in self.appdir.rglob('*'):
            if path.is_symlink() or not path.is_file() or not os.access(path, os.X_OK):
                continue
            with path.open('rb') as stream:
                head = stream.readline()
                if not head.startswith(b'#!'):
                    continue
                rest = stream.read()
            first = head.rstrip(b'\n')
            if pattern.match(first) and first != b'#!/usr/bin/env python3':
                path.write_bytes(b'#!/usr/bin/env python3\n' + rest)
                changed += 1
            elif re.match(rb'^#!\s*/usr/bin/python(?:2|\s|$)', first):
                self.problems.append(f'unsupported interpreter in {path}: {first.decode(errors="replace")}')
        log(f'rewrote {changed} Python shebangs to /usr/bin/env python3')

    def strip_own_binaries(self) -> None:
        count = 0
        for path in self.overlay.rglob('*'):
            if is_elf(path) and path.name != 'libmujoco.so.3.9.0':
                run(['strip', '--strip-unneeded', str(path)])
                count += 1
        log(f'stripped {count} simulator binaries')

    def fix_rpaths(self) -> None:
        """Rewrite absolute RPATH/RUNPATH entries; they would point at the builder's filesystem."""
        own_lib = self.overlay / 'lib'
        for path in sorted(p for p in self.appdir.rglob('*') if is_elf(p)):
            rpath = read_rpath(path)
            if not rpath:
                continue
            entries = rpath.split(':')
            fixed: list[str] = []
            for entry in entries:
                if entry.startswith('$ORIGIN'):
                    fixed.append(entry)
                elif inside(Path(entry), ROS):
                    fixed.append(origin_path(self.ros / Path(entry).relative_to(ROS), path.parent))
                elif inside(path, self.overlay):
                    # e.g. the hardware plugin's build-time MuJoCo directory; libmujoco is in lib/.
                    fixed.append(origin_path(own_lib, path.parent))
            fixed = list(dict.fromkeys(fixed))
            if fixed != entries:
                if fixed:
                    run(['patchelf', '--set-rpath', ':'.join(fixed), str(path)])
                else:
                    run(['patchelf', '--remove-rpath', str(path)])
                log(f'rpath {path.relative_to(self.appdir)}: {rpath} -> {":".join(fixed) or "(none)"}')

    def collect_shared_libraries(self) -> None:
        """Copy every shared-library dependency that is neither bundled nor on the excludelist."""
        env = {'PATH': '/usr/bin:/bin', 'LC_ALL': 'C', 'LD_LIBRARY_PATH': ':'.join(self.library_path)}
        line_re = re.compile(r'^\s*(\S+) => (?:not found|(\S+) \(0x[0-9a-f]+\))\s*$')

        def ldd(path: Path):
            result = subprocess.run(['ldd', str(path)], env=env, text=True, capture_output=True)
            if result.returncode != 0:
                return path, []
            return path, [m.groups() for m in map(line_re.match, result.stdout.splitlines()) if m]

        self.usrlib.mkdir(parents=True, exist_ok=True)
        pending = [p for p in self.appdir.rglob('*') if is_elf(p)]
        scanned: set[Path] = set()
        missing: dict[str, set[str]] = {}
        with concurrent.futures.ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as pool:
            while pending:
                batch = [p for p in dict.fromkeys(pending) if p not in scanned]
                pending = []
                scanned.update(batch)
                for elf, deps in pool.map(ldd, batch):
                    user = str(elf.relative_to(self.appdir))
                    for soname, resolved in deps:
                        if soname in self.excluded:
                            self.host_sonames.setdefault(soname, set()).add(user)
                            continue
                        if resolved is None:
                            missing.setdefault(soname, set()).add(user)
                            continue
                        source = Path(resolved)
                        if inside(source.resolve(), self.appdir) or inside(source, self.appdir):
                            continue
                        if inside(source.resolve(), ROS):
                            missing.setdefault(f'{soname} (in a dropped ROS package)', set()).add(user)
                            continue
                        target = self.usrlib / soname
                        if not target.exists():
                            shutil.copy2(source.resolve(), target)
                            self.origins[target] = source
                            pending.append(target)
        for soname, users in sorted(missing.items()):
            self.problems.append(f'unresolved library {soname}, needed by {", ".join(sorted(users)[:3])}')
        log(f'scanned {len(scanned)} ELF files; {len(list(self.usrlib.glob("*.so*")))} system '
            f'libraries bundled; {len(self.host_sonames)} sonames expected from the host')

    def compile_python(self) -> None:
        result = subprocess.run(
            [sys.executable, '-m', 'compileall', '-q', '-j', '0', '--invalidation-mode',
             'unchecked-hash', str(self.usr / 'lib'), str(self.appdir / 'opt')],
            text=True, capture_output=True)
        failures = [line for line in result.stdout.splitlines() if line.startswith('***')]
        log(f'pre-compiled Python modules ({len(failures)} files could not be compiled)')
        for line in failures[:10]:
            log(f'  {line}')

    def check(self) -> None:
        """Static gates: the AppDir must not reference the builder's filesystem."""
        for path in self.appdir.rglob('*'):
            rel = path.relative_to(self.appdir)
            if path.is_symlink():
                target = (path.parent / os.readlink(path)).resolve()
                if not inside(target, self.appdir) or not target.exists():
                    self.problems.append(f'symlink {rel} -> {os.readlink(path)} leaves the AppDir or dangles')
            elif is_elf(path):
                bad = [e for e in read_rpath(path).split(':') if e and not e.startswith('$ORIGIN')]
                if bad:
                    self.problems.append(f'absolute rpath in {rel}: {":".join(bad)}')
        for resource, package in (('hardware_interface__pluginlib__plugin', 'lite6_hardware'),
                                  ('controller_interface__pluginlib__plugin', 'lite6_controllers')):
            index = self.overlay / 'share/ament_index/resource_index' / resource / package
            if not index.is_file():
                self.problems.append(f'missing pluginlib resource {resource}/{package}')
                continue
            xml = self.overlay / index.read_text().strip()
            for library in ET.parse(xml).getroot().iter('library'):
                if not (self.overlay / 'lib' / f'lib{library.get("path")}.so').is_file():
                    self.problems.append(f'plugin library lib{library.get("path")}.so missing')
        for required in ('AppRun', 'six-axis-robot-sim.desktop', 'six-axis-robot-sim.png', '.DirIcon',
                         'usr/bin/python3', 'opt/ros/jazzy/bin/ros2',
                         'usr/share/six-axis-robot-sim/environment.sh'):
            if not (self.appdir / required).exists():
                self.problems.append(f'missing {required}')

    def write_licenses_and_manifest(self) -> None:
        licenses = self.usr / 'share/licenses'
        (licenses / 'six-axis-robot-sim').mkdir(parents=True, exist_ok=True)
        shutil.copy2(self.repo / 'LICENSE', licenses / 'six-axis-robot-sim/LICENSE')
        menagerie = self.overlay / 'share/lite6_description/mujoco/MENAGERIE_LICENSE'
        (licenses / 'mujoco_menagerie').mkdir(exist_ok=True)
        shutil.copy2(menagerie, licenses / 'mujoco_menagerie/LICENSE')

        # Attribute every copied system file to its Debian package.
        owners: set[str] = set(self.ros_packages) | set(self.python_packages)
        sources = sorted({str(src) for dst, src in self.origins.items()
                          if not inside(src, ROS) and not inside(src, SYSTEM_DIST)
                          and not inside(src, self.repo)})
        candidates: dict[str, str] = {}
        for src in sources:
            for variant in {src, os.path.realpath(src), re.sub(r'^/lib/', '/usr/lib/', src),
                            re.sub(r'^/usr/lib/', '/lib/', os.path.realpath(src))}:
                candidates[variant] = src
        names = sorted(candidates)
        for i in range(0, len(names), 400):
            result = subprocess.run(['dpkg-query', '-S', *names[i:i + 400]], text=True,
                                    capture_output=True)
            for line in result.stdout.splitlines():
                packages, _, _ = line.partition(': ')
                if not packages.startswith('diversion'):
                    owners.update(p.strip().split(':')[0] for p in packages.split(','))
        host_packages: set[str] = set()
        for soname in self.host_sonames:
            for path in (Path('/usr/lib') / TRIPLET / soname, Path('/lib') / TRIPLET / soname):
                result = subprocess.run(['dpkg-query', '-S', str(path)], text=True, capture_output=True)
                if result.returncode == 0:
                    host_packages.add(result.stdout.split(':')[0].split(',')[0].strip())
                    break

        rows = []
        for package in sorted(owners):
            version = self.db.version.get(package, '?')
            license_name = ''
            if package.startswith('ros-jazzy-'):
                manifests = [f for f in self.db.files(package)
                             if f.name == 'package.xml' and inside(f, ROS / 'share')]
                if manifests:
                    root = ET.parse(manifests[0]).getroot()
                    license_name = ', '.join(t.text.strip() for t in root.iter('license') if t.text)
            copyright_file = Path('/usr/share/doc') / package / 'copyright'
            if copyright_file.is_file():
                (licenses / package).mkdir(exist_ok=True)
                shutil.copy2(copyright_file, licenses / package / 'copyright')
            rows.append((package, version, license_name or f'see {package}/copyright'))

        width = max(len(r[0]) for r in rows)
        notices = [
            'Six-Axis Robot Simulator AppImage - third-party notices',
            '=' * 55,
            '',
            'The simulator source code is licensed under the MIT License (six-axis-robot-sim/LICENSE).',
            'This AppImage also bundles the third-party components listed below, each under its own',
            'license. Their license and copyright texts are in the directories next to this file.',
            '',
            'Notable components:',
            '  * MuJoCo 3.9.0 - Apache License 2.0 (mujoco/LICENSE, mujoco/THIRD_PARTY_NOTICES).',
            '  * Robot model from MuJoCo Menagerie (mujoco_menagerie/LICENSE).',
            '  * PyQt5 - GNU General Public License v3 (python3-pyqt5/copyright).',
            '  * Qt 5 - GNU Lesser General Public License v3 (libqt5*/copyright).',
            '  * ROS 2 Jazzy - Apache License 2.0 / BSD licenses, per package below.',
            '',
            'Source code for every bundled Ubuntu or ROS package is available from the Ubuntu',
            '(archive.ubuntu.com) and ROS (packages.ros.org) package archives at the versions below.',
            '',
            f'{"Package".ljust(width)}  Version / License',
            f'{"-" * width}  {"-" * 40}',
            *[f'{name.ljust(width)}  {version}  ({license_name})' for name, version, license_name in rows],
        ]
        (licenses / 'THIRD_PARTY_NOTICES.txt').write_text('\n'.join(notices) + '\n')

        tools = Path('/opt/appimage/VERSIONS')
        manifest = {
            'version': self.args.version,
            # git describe --dirty of the repository the AppImage was built from.
            'source': self.args.source,
            'built_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
            'builder_image': self.args.builder_image,
            'appimage_tools': tools.read_text().strip() if tools.exists() else 'unknown',
            'python': sys.version.split()[0],
            'ros_packages_dropped': sorted(self.dropped),
            'bundled_packages': {name: version for name, version, _ in rows},
            'host_sonames': sorted(self.host_sonames),
            'host_packages': sorted(host_packages),
        }
        (self.share / 'MANIFEST.json').write_text(json.dumps(manifest, indent=2) + '\n')
        (self.share / 'host_packages.txt').write_text('\n'.join(sorted(host_packages)) + '\n')
        log(f'licenses for {len(rows)} packages; host packages: {" ".join(sorted(host_packages))}')

    def report(self) -> None:
        groups = {
            'simulator packages + MuJoCo': self.overlay, 'ROS 2 runtime': self.ros,
            'Python stdlib': self.usr / 'lib' / PYTHON,
            'Python modules': self.usr / 'lib/python3/dist-packages',
            'system libraries + Qt plugins': self.usrlib,
        }
        for label, path in groups.items():
            log(f'{label:32s} {du(path) / 2**20:7.1f} MiB')
        log(f'{"total":32s} {du(self.appdir) / 2**20:7.1f} MiB')

    def run(self) -> int:
        steps = (
            self.clean_install_tree, self.copy_mujoco, self.resolve_closure, self.copy_ros,
            self.copy_python, self.copy_qt_plugins, self.copy_dlopen_libraries, self.copy_app_files,
            self.generate_environment, self.fix_shebangs, self.strip_own_binaries,
            # Before the closure, so ldd resolves libmujoco inside the AppDir; again afterwards
            # for the system libraries the closure copied in.
            self.fix_rpaths, self.collect_shared_libraries, self.fix_rpaths,
            self.compile_python, self.write_licenses_and_manifest, self.check, self.report,
        )
        for step in steps:
            log(f'--- {step.__name__}')
            step()
        if self.problems:
            for problem in self.problems:
                print(f'[stage] ERROR: {problem}', file=sys.stderr)
            return 1
        log('AppDir staged without problems')
        return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--appdir', required=True)
    parser.add_argument('--repo', required=True)
    parser.add_argument('--roots', required=True, help='file with the resolved runtime apt packages')
    parser.add_argument('--version', required=True)
    parser.add_argument('--source', default='unknown', help='git describe --dirty of the source tree')
    parser.add_argument('--builder-image', default='unknown')
    return Stager(parser.parse_args()).run()


if __name__ == '__main__':
    sys.exit(main())

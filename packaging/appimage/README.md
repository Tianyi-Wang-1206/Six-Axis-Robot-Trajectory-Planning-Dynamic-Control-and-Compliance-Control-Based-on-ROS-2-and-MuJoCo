# Six-Axis Robot Simulator AppImage

This directory builds a single-file AppImage that contains both simulator versions (Studio and Debugging), the ROS 2 Jazzy runtime, Python 3.12, PyQt5 and MuJoCo. Users don't need ROS or any Python packages installed. A small launcher window, titled "Six-Axis Robot Simulator", lets them pick which version to start.

## Build

```bash
packaging/appimage/build_appimage.sh     # -> dist/Six-Axis-Robot-Sim-<version>-x86_64.AppImage
packaging/appimage/smoke_test.sh         # verify it in clean Ubuntu 24.04 containers
```

Requirements: Podman or Docker, network access the first time the builder image is created, and about 6 GB of free disk space.

Options:

| Option | Effect |
| :--- | :--- |
| `--version X.Y.Z` | Overrides the release version in [`VERSION`](VERSION) |
| `--engine podman\|docker` | Selects the container engine |
| `--no-cache` | Rebuilds the builder image |
| `--keep-appdir` | Keeps the unpacked tree in `dist/.work/` |

The file name carries only the release version. The exact source state (`git describe --dirty`) is recorded in `usr/share/six-axis-robot-sim/MANIFEST.json` inside the AppImage.

The build runs entirely inside a container. Your repository is mounted read-only, so your workspace's `build/`, `install/` and `log/` directories are never touched.

## What the AppImage contains

| Included | Excluded |
| :--- | :--- |
| The 10 runtime packages in `src/` (everything except the test package), built as Release with `BUILD_TESTING=OFF` | The test package, the planner GTests, `demo/`, `media/`, `music/`, `docs/`, `test_artifacts/`, `FK-and-IK.mw` |
| `libmujoco.so.3.9.0` and the MuJoCo licenses | MuJoCo's `bin/`, `model/`, `sample/`, `simulate/`, `wasm/` and `include/` |
| The ROS 2 runtime packages these packages need | ROS build, code-generation and lint tooling, headers, CMake files and static libraries |
| Python 3.12, numpy, scipy, PyYAML, PyQt5 (QtCore, QtGui and QtWidgets only), pinocchio and coal | Python's test suite, IDLE, tkinter and lib2to3; `tests/` directories of numpy and scipy |
| Every other shared library, except the host libraries listed in [`excludelist`](excludelist) | glibc, OpenGL/EGL, X11/xcb, fontconfig/freetype, libstdc++ and other libraries every desktop provides |

## How the build works

1. [`Containerfile`](Containerfile) creates the builder image from `ros:jazzy-ros-base-noble`. It installs the dependencies of the shipped packages with rosdep, plus pinned, checksum-verified copies of `appimagetool` and the AppImage runtime.
2. [`container_build.sh`](container_build.sh) runs `colcon build --merge-install` into `Six-Axis-Robot-Sim.AppDir/opt/six-axis-robot-sim`, without `--symlink-install`.
3. [`stage.py`](stage.py) completes the AppDir:
   - Copies the ROS packages in the runtime dependency closure, pruned of headers and build tooling.
   - Copies the Python interpreter and modules, and the Qt platform plugins (with a `qt.conf`).
   - Collects every remaining shared-library dependency with `ldd`, skipping the excludelist.
   - Rewrites `#!/usr/bin/python3` shebangs to `#!/usr/bin/env python3` and rewrites absolute RPATHs to `$ORIGIN`.
   - Generates `usr/share/six-axis-robot-sim/environment.sh` from the packages' ament environment hooks.
   - Pre-compiles the Python files and writes license notices and a manifest.
   - Fails on any unresolved library, absolute RPATH, or symlink that leaves the AppDir.
4. The staged AppDir is run with an empty environment: `--selftest`, then `--smoke-test` for both versions with `--strict-bundle`. That option fails if any process loads a library from outside the AppDir.
5. `appimagetool` packs the AppDir with the static type-2 runtime, so users don't need `libfuse2`.

[`smoke_test.sh`](smoke_test.sh) repeats step 4 with the finished AppImage in a plain `ubuntu:24.04` container. That container has only the packages listed in `usr/share/six-axis-robot-sim/host_packages.txt` installed, and no Python. It then runs both versions again under Xvfb with Mesa's software renderer (`--smoke-test <stack> --viewer`), which covers the MuJoCo viewer's OpenGL window, the Qt X11 platform plugin and the window scaling. Evidence goes to `test_artifacts/appimage_<UTC time>/`, or to `$ROBOT_SIM_ARTIFACT_DIR` if set.

## Using the AppImage

```bash
chmod +x Six-Axis-Robot-Sim-*.AppImage
./Six-Axis-Robot-Sim-*.AppImage                    # launcher window
./Six-Axis-Robot-Sim-*.AppImage studio viewer:=false
./Six-Axis-Robot-Sim-*.AppImage debug
./Six-Axis-Robot-Sim-*.AppImage --selftest         # check this computer
./Six-Axis-Robot-Sim-*.AppImage --help
```

- **One stack at a time.** The launcher runs one stack at a time. It takes the same lock as the live test suite and refuses to start while other simulator backend processes are running.
- **Isolated sessions.** Each session gets its own shared-memory namespace and a ROS domain in 50–99 (or `ROS_DOMAIN_ID`, if set). DDS discovery is limited to localhost.
- **Shutdown and cleanup.** Closing the Studio IDE or the Debugging HMI shuts the whole stack down. The Stop button and Ctrl+C do the same. Shared-memory segments are removed afterwards.
- **Logs.** Logs are written to `~/.ros/log`. Friction-identification recordings go to `~/.ros/lite6_sysid` (a path chosen by the code under `src/`).
- **Viewer frame rate.** The MuJoCo viewer always runs at the bringup default of 60 FPS.

### Window scaling

The launcher and both HMIs keep the proportions they have on a 2560×1440 screen with 125 % desktop scaling, which is a logical screen of 2048×1152 pixels.

- **How it works.** Each screen gets a Qt scale factor of min(width / 2048, height / 1152), measured in device pixels and passed to every Qt window through `QT_SCREEN_SCALE_FACTORS`. On the reference desktop that equals Qt's own scale (2.0), so nothing changes there.
- **Examples.** A 3840×2160 screen gets 1.88, and a 2560×1440 screen at 100 % gets 1.25.
- **Smaller screens.** The factor never goes below 1.0, because Qt 5 renders scale factors under 1 incorrectly (clipped text, unpainted widgets). Screens smaller than 2048×1152 device pixels, such as 1920×1080 at 100 %, use Qt's normal size, and the window manager keeps oversized windows on screen.
- **Overrides.** `ROBOT_SIM_UI_SCALE=<number>` (1 to 8) forces a factor, and `ROBOT_SIM_UI_SCALE=system` keeps the desktop's own Qt scaling.
- **The MuJoCo viewer.** Its window is sized by its own code under `src/`, from the monitor's work area and content scale.

**Host requirements:**
- An x86-64 Linux system with glibc 2.39 or newer (Ubuntu 24.04+, Debian 13+, Fedora 40+, or a current Arch Linux).
- An OpenGL driver, and X11 or XWayland.
- If FUSE is unavailable, run `./Six-Axis-Robot-Sim-*.AppImage --appimage-extract-and-run`.
- The physics thread requests `SCHED_FIFO` priority 60. That only takes effect if the user is allowed real-time priority (for example, through `/etc/security/limits.d`). Otherwise it runs at normal priority and logs a warning.

## Files

| File | Purpose |
| :--- | :--- |
| `build_appimage.sh` | Host entry point: builds the builder image and runs the container build |
| `VERSION` | Release version used in the AppImage name |
| `Containerfile` | Builder image definition |
| `container_build.sh` | Compile, stage, verify and pack (runs inside the container) |
| `stage.py` | Assembles the AppDir |
| `excludelist` | Libraries taken from the host (from the AppImage project's excludelist) |
| `AppRun` | Entry point: host checks, environment isolation, dispatch |
| `six_axis_robot_sim/` | Launcher window, session management, window scaling, `--selftest`, `--smoke-test`, and the wrapper launch file |
| `smoke_test.sh` | Verification of a finished AppImage in clean containers |
| `six-axis-robot-sim.desktop`, `six-axis-robot-sim.svg` | Desktop entry and icon |

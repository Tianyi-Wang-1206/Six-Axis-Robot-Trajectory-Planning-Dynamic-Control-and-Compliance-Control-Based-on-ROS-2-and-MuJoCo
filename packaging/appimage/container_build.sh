#!/usr/bin/env bash
# Runs inside the builder container (started by build_appimage.sh): compile the shipped
# packages, stage the AppDir, verify it, and pack the AppImage into /out.
set -euo pipefail

SRC=/src
OUT=/out
WORK=/work
APPDIR="$WORK/Six-Axis-Robot-Sim.AppDir"
VERSION="${ROBOT_SIM_VERSION:?ROBOT_SIM_VERSION must be set}"
read -r -a PACKAGES <<< "${ROBOT_SIM_PACKAGES:?ROBOT_SIM_PACKAGES must list the packages to build}"
OUTPUT="$OUT/Six-Axis-Robot-Sim-$VERSION-x86_64.AppImage"
VERIFY_DIR="$OUT/.work/verify"
export HOME="${HOME:-/tmp/home}"
mkdir -p "$HOME"

section() { printf '\n==> %s\n' "$*"; }

set +u
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
set -u
export MUJOCO_DIR="$SRC/mujoco-3.9.0"

section "Copying the shipped packages (${#PACKAGES[@]})"
rm -rf "$WORK/ws" "$APPDIR"
mkdir -p "$WORK/ws/src"
tar -C "$SRC/src" --exclude='__pycache__' --exclude='.pytest_cache' -cf - "${PACKAGES[@]}" \
  | tar -C "$WORK/ws/src" -xf -

section "colcon build (Release, tests off)"
cd "$WORK/ws"
# LITE6_ENABLE_NATIVE_TUNE is the CMake option defined by the packages under src/.
colcon --log-base "$WORK/ws/log" build \
  --build-base "$WORK/ws/build" --install-base "$APPDIR/opt/six-axis-robot-sim" --merge-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DLITE6_ENABLE_NATIVE_TUNE=OFF \
  -Wno-dev

section "Staging the AppDir"
python3 "$SRC/packaging/appimage/stage.py" --appdir "$APPDIR" --repo "$SRC" \
  --roots /opt/runtime_apt_roots.txt --version "$VERSION" \
  --source "${ROBOT_SIM_SOURCE:-unknown}" --builder-image "${ROBOT_SIM_BUILDER_IMAGE:-unknown}"
desktop-file-validate "$APPDIR/six-axis-robot-sim.desktop"

# Run the staged AppDir with an empty environment: nothing from the builder's ROS setup leaks in,
# and --strict-bundle reports any library that is loaded from outside the AppDir.
run_appdir() {
  env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 QT_QPA_PLATFORM=offscreen \
    "$APPDIR/AppRun" "$@"
}
if [[ "${ROBOT_SIM_SKIP_VERIFY:-0}" != 1 ]]; then
  rm -rf "$VERIFY_DIR"
  section "Self-test of the staged AppDir"
  run_appdir --selftest
  section "Smoke test: Studio"
  run_appdir --smoke-test studio --strict-bundle --artifacts "$VERIFY_DIR/studio"
  section "Smoke test: Debugging"
  run_appdir --smoke-test debug --strict-bundle --artifacts "$VERIFY_DIR/debug"
fi

section "Packing $OUTPUT"
rm -f "$OUTPUT" "$OUTPUT.sha256"
ARCH=x86_64 "$APPIMAGETOOL" --no-appstream --runtime-file "$APPIMAGE_RUNTIME" \
  "$APPDIR" "$OUTPUT"
(cd "$OUT" && sha256sum "$(basename "$OUTPUT")" > "$(basename "$OUTPUT").sha256")

if [[ "${ROBOT_SIM_KEEP_APPDIR:-0}" == 1 ]]; then
  rm -rf "$OUT/.work/$(basename "$APPDIR")"
  cp -a "$APPDIR" "$OUT/.work/"
fi
ls -lh "$OUTPUT"

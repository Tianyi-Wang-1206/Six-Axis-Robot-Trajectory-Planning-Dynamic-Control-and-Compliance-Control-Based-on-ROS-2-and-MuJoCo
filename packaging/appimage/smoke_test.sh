#!/usr/bin/env bash
# Verify a built AppImage in a bare Ubuntu 24.04 container that has no ROS, no Python and no Qt,
# only the host libraries the AppImage declares (usr/share/six-axis-robot-sim/host_packages.txt);
# then again under Xvfb with Mesa, to exercise the MuJoCo viewer and the Qt X11 platform plugin.
#
# Usage: packaging/appimage/smoke_test.sh [--engine podman|docker] [path/to/Six-Axis-Robot-Sim-*.AppImage]
# Evidence: test_artifacts/appimage_<UTC time>/ (or $ROBOT_SIM_ARTIFACT_DIR)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
IMAGE="localhost/six-axis-robot-sim-smoke:noble"
X11_IMAGE="localhost/six-axis-robot-sim-smoke-x11:noble"
HOST_LIST="usr/share/six-axis-robot-sim/host_packages.txt"

engine=""
appimage=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --engine) engine="${2:?--engine needs a value}"; shift 2 ;;
    -h|--help) sed -n '2,7p' "$0"; exit 0 ;;
    *) appimage="$1"; shift ;;
  esac
done
if [[ -z "$engine" ]]; then
  if command -v podman >/dev/null 2>&1; then engine=podman; else engine=docker; fi
fi
if [[ -z "$appimage" ]]; then
  appimage="$(ls -t "$REPO_ROOT"/dist/Six-Axis-Robot-Sim-*-x86_64.AppImage 2>/dev/null | head -n 1 || true)"
fi
[[ -f "$appimage" ]] || { echo "No AppImage found; build one with build_appimage.sh" >&2; exit 1; }
appimage="$(readlink -f "$appimage")"

artifacts="${ROBOT_SIM_ARTIFACT_DIR:-$REPO_ROOT/test_artifacts/appimage_$(date -u +%Y%m%dT%H%M%SZ)}"
mkdir -p "$artifacts" "$REPO_ROOT/dist/.work"
work="$(mktemp -d "$REPO_ROOT/dist/.work/smoke.XXXXXX")"
trap 'rm -rf "$work"' EXIT

echo "==> Reading the host package list from $(basename "$appimage")"
(cd "$work" && "$appimage" --appimage-extract "$HOST_LIST" >/dev/null)
packages="$(tr '\n' ' ' < "$work/squashfs-root/$HOST_LIST")"
echo "    $packages"
cp "$work/squashfs-root/$HOST_LIST" "$artifacts/"
sha256sum "$appimage" > "$artifacts/appimage.sha256"

echo "==> Building the bare test image $IMAGE"
"$engine" build -t "$IMAGE" -f - "$work" <<EOF
FROM docker.io/library/ubuntu:24.04
RUN apt-get update \\
 && apt-get install -y --no-install-recommends $packages \\
 && rm -rf /var/lib/apt/lists/*
EOF

user_args=()
if [[ "$engine" == docker ]]; then user_args=(--user "$(id -u):$(id -g)"); fi

echo "==> Running the self-test and both smoke tests (evidence: $artifacts)"
"$engine" run --rm --network none --shm-size 1g "${user_args[@]}" \
  -v "$appimage:/opt/Six-Axis-Robot-Sim.AppImage:ro" -v "$artifacts:/artifacts" \
  "$IMAGE" /bin/bash -euo pipefail -c '
    if command -v python3 >/dev/null 2>&1; then echo "python3 must not exist in this image"; exit 1; fi
    cd /tmp && /opt/Six-Axis-Robot-Sim.AppImage --appimage-extract >/dev/null
    run() {
      env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 QT_QPA_PLATFORM=offscreen \
        /tmp/squashfs-root/AppRun "$@"
    }
    run --version
    run --selftest
    run --smoke-test studio --strict-bundle --artifacts /artifacts/studio
    run --smoke-test debug --strict-bundle --artifacts /artifacts/debug
  ' 2>&1 | tee "$artifacts/container.log"

# Second pass with a virtual X server and Mesa's software renderer: exercises the GLFW/OpenGL
# MuJoCo viewer and the Qt xcb platform plugin, which the headless pass above does not load.
echo "==> Building the X11 test image $X11_IMAGE (bare image + Xvfb + Mesa)"
"$engine" build -t "$X11_IMAGE" -f - "$work" <<EOF
FROM $IMAGE
RUN apt-get update \\
 && apt-get install -y --no-install-recommends xvfb xauth libgl1-mesa-dri \\
 && rm -rf /var/lib/apt/lists/*
EOF

echo "==> Running both stacks with the MuJoCo viewer and Qt on X11 (Xvfb)"
"$engine" run --rm --network none --shm-size 1g "${user_args[@]}" \
  -v "$appimage:/opt/Six-Axis-Robot-Sim.AppImage:ro" -v "$artifacts:/artifacts" \
  "$X11_IMAGE" /bin/bash -euo pipefail -c '
    cd /tmp && /opt/Six-Axis-Robot-Sim.AppImage --appimage-extract >/dev/null
    run() {
      xvfb-run -a -s "-screen 0 1280x800x24" sh -c "env -i HOME=/tmp PATH=/usr/bin:/bin \
        LANG=C.UTF-8 DISPLAY=\$DISPLAY XAUTHORITY=\$XAUTHORITY /tmp/squashfs-root/AppRun $*"
    }
    run --smoke-test studio --viewer --artifacts /artifacts/studio_viewer
    run --smoke-test debug --viewer --artifacts /artifacts/debug_viewer
  ' 2>&1 | tee "$artifacts/container_x11.log"
echo "==> AppImage verified; evidence in $artifacts"

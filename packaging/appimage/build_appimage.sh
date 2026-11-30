#!/usr/bin/env bash
# Build the Six-Axis Robot Simulator AppImage inside a clean ROS 2 Jazzy container.
#
# The repository is mounted read-only; the workspace's own build/, install/ and log/ directories
# are never touched. Output: dist/Six-Axis-Robot-Sim-<version>-x86_64.AppImage
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
DIST="$REPO_ROOT/dist"
WORK="$DIST/.work"
IMAGE="localhost/six-axis-robot-sim-builder:jazzy"
# Every package under src/ except the test package. The controller package is listed explicitly:
# it is loaded through pluginlib by type name, so no other package declares a dependency on it.
RUNTIME_PACKAGES=(
  lite6_interfaces lite6_description lite6_kinematics lite6_hardware lite6_controllers
  lite6_studio_planner lite6_planner lite6_hmi lite6_studio_hmi lite6_bringup
)

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Options:
  --version X.Y.Z         Release version (default: packaging/appimage/VERSION)
  --engine podman|docker  Container engine (default: podman, else docker)
  --no-cache              Rebuild the builder image from scratch
  --keep-appdir           Keep the staged AppDir in dist/.work/ for inspection
  -h, --help              Show this help
EOF
}

engine=""
version=""
no_cache=()
keep_appdir=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --version) version="${2:?--version needs a value}"; shift 2 ;;
    --engine) engine="${2:?--engine needs a value}"; shift 2 ;;
    --no-cache) no_cache=(--no-cache); shift ;;
    --keep-appdir) keep_appdir=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ -z "$engine" ]]; then
  if command -v podman >/dev/null 2>&1; then engine=podman
  elif command -v docker >/dev/null 2>&1; then engine=docker
  else echo "Neither podman nor docker is installed." >&2; exit 1
  fi
fi

if [[ -z "$version" ]]; then
  version="$(tr -d '[:space:]' < "$SCRIPT_DIR/VERSION")"
fi
if [[ ! "$version" =~ ^[0-9]+\.[0-9]+\.[0-9]+([.-][A-Za-z0-9.]+)?$ ]]; then
  echo "Invalid version '$version' (expected X.Y.Z)" >&2
  exit 2
fi
# The exact source state goes into the AppImage manifest, not into the file name.
source_state="$(git -C "$REPO_ROOT" describe --always --dirty --abbrev=12 2>/dev/null || echo unknown)"

echo "==> Preparing build context ($engine, version $version, source $source_state)"
mkdir -p "$WORK"
rm -rf "$WORK/context"   # left behind by earlier versions of this script
context="$(mktemp -d "$WORK/image-context.XXXXXX")"
trap 'rm -rf "$context"' EXIT
# Only the package manifests (rosdep reads the package name from package.xml, not the path).
index=0
for pkg in "${RUNTIME_PACKAGES[@]}"; do
  index=$((index + 1))
  mkdir -p "$context/deps/pkg$index"
  cp "$REPO_ROOT/src/$pkg/package.xml" "$context/deps/pkg$index/"
done
cp "$SCRIPT_DIR/Containerfile" "$context/Containerfile"

echo "==> Building builder image $IMAGE"
build_args=("${no_cache[@]}")
# Podman's default OCI image format ignores SHELL, which would drop pipefail from RUN steps.
if [[ "$engine" == podman ]]; then build_args+=(--format docker); fi
"$engine" build "${build_args[@]}" -t "$IMAGE" -f "$context/Containerfile" "$context"
rm -rf "$context"
image_id="$("$engine" image inspect "$IMAGE" --format '{{.Id}}')"

run_args=(--rm --network none --shm-size 1g
  -v "$REPO_ROOT:/src:ro" -v "$DIST:/out"
  -e ROBOT_SIM_VERSION="$version" -e ROBOT_SIM_SOURCE="$source_state"
  -e ROBOT_SIM_BUILDER_IMAGE="$image_id" -e ROBOT_SIM_KEEP_APPDIR="$keep_appdir"
  -e ROBOT_SIM_PACKAGES="${RUNTIME_PACKAGES[*]}")
if [[ "$engine" == docker ]]; then
  # Rootless podman maps container root to the invoking user; docker needs an explicit user.
  run_args+=(--user "$(id -u):$(id -g)" -e HOME=/tmp/home)
fi

echo "==> Compiling, staging and packing inside the container"
"$engine" run "${run_args[@]}" "$IMAGE" /src/packaging/appimage/container_build.sh

echo "==> Done:"
ls -lh "$DIST"/Six-Axis-Robot-Sim-"$version"-x86_64.AppImage

#!/usr/bin/env bash
set -euo pipefail

# Commercial-grade multi-tier V&V test runner for the six-axis robot simulation stack.
# Works when invoked from either src/lite6_tests/scripts/run_all_tests.sh or
# install/lite6_tests/share/lite6_tests/scripts/run_all_tests.sh.
# Usage:
#   ./src/lite6_tests/scripts/run_all_tests.sh [--build] [--unit] [--hil] [--all]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

find_ws_root() {
  if [[ -n "${LITE6_WS_ROOT:-}" && -d "${LITE6_WS_ROOT}/src/lite6_tests" ]]; then
    cd "${LITE6_WS_ROOT}" && pwd
    return 0
  fi
  local dir="$SCRIPT_DIR"
  while [[ "$dir" != "/" ]]; do
    if [[ -d "$dir/src/lite6_tests" || ( -f "$dir/install/setup.bash" && -d "$dir/src" ) ]]; then
      echo "$dir"
      return 0
    fi
    dir="$(dirname "$dir")"
  done
  return 1
}

WS_ROOT="$(find_ws_root)" || {
  echo "Error: Could not locate workspace root from $SCRIPT_DIR (set LITE6_WS_ROOT to override)." >&2
  exit 1
}
cd "$WS_ROOT"

# Keep evidence outside build/install/log so the next mandatory clean build preserves it.
RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)_$$"
export LITE6_TEST_ARTIFACT_DIR="${LITE6_TEST_ARTIFACT_DIR:-$WS_ROOT/test_artifacts/$RUN_ID}"
mkdir -p "$LITE6_TEST_ARTIFACT_DIR"
exec > >(tee "$LITE6_TEST_ARTIFACT_DIR/runner.log") 2>&1
STATUS=0
save_artifacts() {
  local result=$?
  trap - EXIT
  set +e
  if [[ "${RUN_UNIT:-0}" -eq 1 ]]; then
    mkdir -p "$LITE6_TEST_ARTIFACT_DIR/unit_results"
    for package in lite6_planner lite6_studio_planner lite6_tests; do
      if [[ -d "build/$package/test_results" ]]; then
        cp -a "build/$package/test_results" "$LITE6_TEST_ARTIFACT_DIR/unit_results/$package"
      fi
      if [[ -d "build/$package/ament_cmake_gtest" ]]; then
        cp -a "build/$package/ament_cmake_gtest" "$LITE6_TEST_ARTIFACT_DIR/unit_results/${package}_gtest"
      fi
      if [[ -d "build/$package/ament_cmake_pytest" ]]; then
        cp -a "build/$package/ament_cmake_pytest" "$LITE6_TEST_ARTIFACT_DIR/unit_results/${package}_pytest"
      fi
    done
  fi
  if [[ "${DO_BUILD:-0}" -eq 1 && -d log/latest_build ]]; then
    cp -aL log/latest_build "$LITE6_TEST_ARTIFACT_DIR/build_logs"
  fi
  printf 'Exit status: %s\n' "$result" > "$LITE6_TEST_ARTIFACT_DIR/exit-status.txt"
  exit "$result"
}
trap save_artifacts EXIT

DO_BUILD=0
RUN_UNIT=0
RUN_HIL=0
EXPLICIT_TIER=0

for arg in "$@"; do
  case "$arg" in
    --build) DO_BUILD=1 ;;
    --unit)  RUN_UNIT=1; EXPLICIT_TIER=1 ;;
    --hil)   RUN_HIL=1; EXPLICIT_TIER=1 ;;
    --all)   RUN_UNIT=1; RUN_HIL=1; EXPLICIT_TIER=1 ;;
    -h|--help)
      echo "Usage: $0 [--build] [--unit] [--hil] [--all]"
      exit 0
      ;;
    *)
      echo "Unknown option: $arg" >&2
      exit 2
      ;;
  esac
done

if [[ "$EXPLICIT_TIER" -eq 0 ]]; then
  RUN_UNIT=1
  RUN_HIL=1
fi

# Configure ROS 2 environment without hardcoding /opt/ros/jazzy when already sourced.
set +u
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
  ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
  if [[ ! -f "$ROS_SETUP" ]]; then
    echo "Error: ROS 2 setup script not found at $ROS_SETUP and AMENT_PREFIX_PATH is unset." >&2
    exit 1
  fi
  source "$ROS_SETUP"
fi
export MUJOCO_DIR="${MUJOCO_DIR:-$WS_ROOT/mujoco-3.9.0}"
export LD_LIBRARY_PATH="$MUJOCO_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
set -u

if [[ "$DO_BUILD" -eq 1 ]]; then
  echo "============================================================"
  echo "[BUILD] Performing clean ROS 2 build (rm -rf build install log)"
  echo "============================================================"
  rm -rf build install log
  colcon build --symlink-install --executor sequential
fi

if [[ ! -f "$WS_ROOT/install/setup.bash" ]]; then
  echo "Error: install/setup.bash not found. Re-run with --build or run colcon build first." >&2
  exit 1
fi

set +u
source "$WS_ROOT/install/setup.bash"
set -u

export PYTHONDONTWRITEBYTECODE=1
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
export ROS_LOG_DIR="$LITE6_TEST_ARTIFACT_DIR/ros"
export CTEST_PARALLEL_LEVEL=1

HIL_DIR="$WS_ROOT/src/lite6_tests/hil"
if [[ ! -d "$HIL_DIR" ]]; then
  HIL_DIR="$(cd "$SCRIPT_DIR/.." && pwd)/hil"
fi
PYTEST_INI="$WS_ROOT/src/lite6_tests/pytest.ini"
if [[ ! -f "$PYTEST_INI" ]]; then
  PYTEST_INI="$(cd "$SCRIPT_DIR/.." && pwd)/pytest.ini"
fi

if [[ "$RUN_UNIT" -eq 1 ]]; then
  echo "============================================================"
  echo "[TIER 1 & 2] Running C++ GTest & Python Contract/SysID/HMI Suites"
  echo "============================================================"
  colcon test --executor sequential \
    --packages-select lite6_planner lite6_studio_planner lite6_tests \
    --event-handlers console_direct+ \
    --return-code-on-test-failure || STATUS=1
  colcon test-result --test-result-base build --verbose || STATUS=1

fi

if [[ "$RUN_HIL" -eq 1 ]]; then
  JUNIT_DIR="$LITE6_TEST_ARTIFACT_DIR/junit"
  mkdir -p "$JUNIT_DIR"

  echo "============================================================"
  echo "[TIER 3A] Running Live Headless MuJoCo HIL: Debugging Stack"
  echo "============================================================"
  python3 -m pytest -c "$PYTEST_INI" -v -s --tb=short \
    --junitxml="$JUNIT_DIR/test_hil_debugging_stack.xunit.xml" \
    "$HIL_DIR/test_hil_debugging_stack.py" || STATUS=1

  echo "============================================================"
  echo "[TIER 3B] Running Live Headless MuJoCo HIL: Studio Stack"
  echo "============================================================"
  python3 -m pytest -c "$PYTEST_INI" -v -s --tb=short \
    --junitxml="$JUNIT_DIR/test_hil_studio_stack.xunit.xml" \
    "$HIL_DIR/test_hil_studio_stack.py" || STATUS=1
fi

echo "============================================================"
if [[ "$STATUS" -eq 0 ]]; then
  echo "[PASS] All selected V&V test tiers passed!"
else
  echo "[FAIL] One or more selected tiers failed; see $LITE6_TEST_ARTIFACT_DIR"
fi
echo "============================================================"
exit "$STATUS"

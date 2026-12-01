#!/usr/bin/env bash
set -euo pipefail

# Multi-tier V&V test runner for the six-axis robot simulation stack.
# Works when invoked from either src/lite6_tests/scripts/run_all_tests.sh or
# install/lite6_tests/share/lite6_tests/scripts/run_all_tests.sh.

usage() {
  cat <<'EOF'
Usage: run_all_tests.sh [TIERS] [OPTIONS]

Tiers (default: --all)
  --unit              Tier 1 C++ GTest and Tier 2 offline Python suites (colcon test)
  --hil               Tier 3 live headless MuJoCo suites (debugging, then studio; never concurrent)
  --all               --unit and --hil

Options
  --build             Clean build first: rm -rf build install log; colcon build --symlink-install
  --repeat N          Run the selected tiers N times; the summary reports per-test pass counts
                      and marks tests that both passed and failed as FLAKY
  --shuffle           Randomize the test order inside every GTest binary (seed is recorded)
  --seed N            Seed for --shuffle (default: random)
  --coverage          Clean --coverage build in test_artifacts/.coverage_workspace, run the
                      selected tiers against it, then write gcov (C++) and coverage.py reports
  --sanitize LIST     Clean -fsanitize=LIST build (e.g. address,undefined) in
                      test_artifacts/.sanitizer_workspace and run the C++ GTest targets only
  -h, --help          Show this help

Environment
  LITE6_TEST_ARTIFACT_DIR          Evidence directory (default: test_artifacts/<UTC run id>)
  LITE6_TEST_UPDATE_CPU_BUDGET_US  CTC update CPU budget in us (default 1000; instrumented
                                   builds default to 20000 because they do not certify timing)
  LITE6_BUILD_JOBS                 Parallel colcon build workers (default: sequential build)
  LITE6_ALLOW_FOREIGN_SIMULATION=1 Allow live tiers next to another simulation backend

Exit status: 0 all selected tests passed and nothing leaked; 1 test failure, flaky test or
leak; 2 usage error; 3 environment error.
EOF
}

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

DO_BUILD=0
RUN_UNIT=0
RUN_HIL=0
EXPLICIT_TIER=0
REPEAT=1
SHUFFLE=0
SEED=""
COVERAGE=0
SANITIZE=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --build) DO_BUILD=1 ;;
    --unit)  RUN_UNIT=1; EXPLICIT_TIER=1 ;;
    --hil)   RUN_HIL=1; EXPLICIT_TIER=1 ;;
    --all)   RUN_UNIT=1; RUN_HIL=1; EXPLICIT_TIER=1 ;;
    --repeat)
      [[ $# -ge 2 && "$2" =~ ^[1-9][0-9]*$ ]] || { echo "--repeat needs a positive integer" >&2; exit 2; }
      REPEAT="$2"; shift ;;
    --shuffle) SHUFFLE=1 ;;
    --seed)
      [[ $# -ge 2 && "$2" =~ ^[0-9]+$ ]] || { echo "--seed needs a non-negative integer" >&2; exit 2; }
      SEED="$2"; shift ;;
    --coverage) COVERAGE=1 ;;
    --sanitize)
      [[ $# -ge 2 && "$2" =~ ^[a-z,]+$ ]] || { echo "--sanitize needs a list such as address,undefined" >&2; exit 2; }
      SANITIZE="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1 (see --help)" >&2; exit 2 ;;
  esac
  shift
done
if [[ "$EXPLICIT_TIER" -eq 0 ]]; then
  RUN_UNIT=1
  RUN_HIL=1
fi
if [[ "$COVERAGE" -eq 1 && -n "$SANITIZE" ]]; then
  echo "--coverage and --sanitize are mutually exclusive" >&2
  exit 2
fi
if [[ -n "$SANITIZE" && "$RUN_HIL" -eq 1 ]]; then
  # Sanitized plugins cannot be loaded into the uninstrumented /opt/ros ros2_control_node.
  echo "[INFO] --sanitize runs the C++ GTest targets only; the live tier is skipped."
  RUN_HIL=0
  RUN_UNIT=1
fi

WS_ROOT="$(find_ws_root)" || {
  echo "Error: Could not locate workspace root from $SCRIPT_DIR (set LITE6_WS_ROOT to override)." >&2
  exit 3
}
cd "$WS_ROOT"

# Keep evidence outside build/install/log so the next mandatory clean build preserves it.
RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)_$$"
export LITE6_TEST_ARTIFACT_DIR="${LITE6_TEST_ARTIFACT_DIR:-$WS_ROOT/test_artifacts/$RUN_ID}"
ART="$LITE6_TEST_ARTIFACT_DIR"
mkdir -p "$ART"
exec > >(tee "$ART/runner.log") 2>&1
STATUS=0

# Normal runs use the workspace trees; instrumented runs use private, always-clean trees.
BUILD_BASE="$WS_ROOT/build"
INSTALL_BASE="$WS_ROOT/install"
LOG_BASE="$WS_ROOT/log"
BUILD_ARGS=()
if [[ "$COVERAGE" -eq 1 ]]; then
  INSTR_ROOT="$WS_ROOT/test_artifacts/.coverage_workspace"
  BUILD_ARGS=(--cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
    "-DCMAKE_C_FLAGS=--coverage" "-DCMAKE_CXX_FLAGS=--coverage -fprofile-update=atomic"
    "-DCMAKE_EXE_LINKER_FLAGS=--coverage" "-DCMAKE_SHARED_LINKER_FLAGS=--coverage")
elif [[ -n "$SANITIZE" ]]; then
  INSTR_ROOT="$WS_ROOT/test_artifacts/.sanitizer_workspace"
  SAN_FLAGS="-fsanitize=$SANITIZE -fno-omit-frame-pointer -fno-sanitize-recover=all"
  BUILD_ARGS=(--cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
    "-DCMAKE_C_FLAGS=$SAN_FLAGS" "-DCMAKE_CXX_FLAGS=$SAN_FLAGS"
    "-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=$SANITIZE" "-DCMAKE_SHARED_LINKER_FLAGS=-fsanitize=$SANITIZE")
fi
if [[ "$COVERAGE" -eq 1 || -n "$SANITIZE" ]]; then
  BUILD_BASE="$INSTR_ROOT/build"
  INSTALL_BASE="$INSTR_ROOT/install"
  LOG_BASE="$INSTR_ROOT/log"
  DO_BUILD=1
fi

save_artifacts() {
  local result=$?
  trap - EXIT
  set +e
  if [[ "${DO_BUILD:-0}" -eq 1 && -d "$LOG_BASE/latest_build" ]]; then
    cp -aL "$LOG_BASE/latest_build" "$ART/build_logs" 2>/dev/null
  fi
  printf 'Exit status: %s\n' "$result" > "$ART/exit-status.txt"
  exit "$result"
}
trap save_artifacts EXIT

banner() {
  echo "============================================================"
  echo "$1"
  echo "============================================================"
}

# Configure ROS 2 without hardcoding /opt/ros/jazzy when it is already sourced.
set +u
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
  ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
  if [[ ! -f "$ROS_SETUP" ]]; then
    echo "Error: ROS 2 setup script not found at $ROS_SETUP and AMENT_PREFIX_PATH is unset." >&2
    exit 3
  fi
  source "$ROS_SETUP"
fi
set -u
BUNDLED_MUJOCO_DIR="$WS_ROOT/mujoco-3.9.0"
if [[ ! -d "$BUNDLED_MUJOCO_DIR/lib" && ! -d "${MUJOCO_DIR:-}/lib" ]]; then
  echo "Error: Bundled MuJoCo not found at $BUNDLED_MUJOCO_DIR." >&2
  exit 3
fi

COLCON_JOBS=(--executor sequential)
if [[ -n "${LITE6_BUILD_JOBS:-}" ]]; then
  COLCON_JOBS=(--parallel-workers "$LITE6_BUILD_JOBS")
fi
if [[ "$DO_BUILD" -eq 1 ]]; then
  banner "[BUILD] Clean ROS 2 build into $BUILD_BASE"
  rm -rf "$BUILD_BASE" "$INSTALL_BASE" "$LOG_BASE"
  colcon --log-base "$LOG_BASE" build --symlink-install "${COLCON_JOBS[@]}" \
    --build-base "$BUILD_BASE" --install-base "$INSTALL_BASE" "${BUILD_ARGS[@]}"
fi

if [[ ! -f "$INSTALL_BASE/setup.bash" ]]; then
  echo "Error: $INSTALL_BASE/setup.bash not found. Re-run with --build or run colcon build first." >&2
  exit 3
fi
set +u
source "$INSTALL_BASE/setup.bash"
set -u

export PYTHONDONTWRITEBYTECODE=1
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
export CTEST_PARALLEL_LEVEL=1
if [[ "$COVERAGE" -eq 1 || -n "$SANITIZE" ]]; then
  export LITE6_TEST_UPDATE_CPU_BUDGET_US="${LITE6_TEST_UPDATE_CPU_BUDGET_US:-20000}"
fi
if [[ -n "$SANITIZE" ]]; then
  # Leak checking is off: ROS 2/DDS keep process-lifetime singletons that are never freed.
  export ASAN_OPTIONS="${ASAN_OPTIONS:-detect_leaks=0:halt_on_error=1:detect_stack_use_after_return=0}"
  export UBSAN_OPTIONS="${UBSAN_OPTIONS:-print_stacktrace=1:halt_on_error=1}"
fi
if [[ "$SHUFFLE" -eq 1 ]]; then
  export GTEST_SHUFFLE=1
  export GTEST_RANDOM_SEED="${SEED:-$(( (RANDOM % 99999) + 1 ))}"
fi

SCRIPTS="$WS_ROOT/src/lite6_tests/scripts"
[[ -d "$SCRIPTS" ]] || SCRIPTS="$SCRIPT_DIR"
HIL_DIR="$WS_ROOT/src/lite6_tests/hil"
[[ -d "$HIL_DIR" ]] || HIL_DIR="$(cd "$SCRIPT_DIR/.." && pwd)/hil"
PYTEST_DIR="$WS_ROOT/src/lite6_tests/pytest"
[[ -d "$PYTEST_DIR" ]] || PYTEST_DIR="$(cd "$SCRIPT_DIR/.." && pwd)/pytest"
PYTEST_INI="$WS_ROOT/src/lite6_tests/pytest.ini"
[[ -f "$PYTEST_INI" ]] || PYTEST_INI="$(cd "$SCRIPT_DIR/.." && pwd)/pytest.ini"
TEST_PACKAGES=(lite6_planner lite6_studio_planner lite6_tests)

python3 - "$ART/run_environment.json" <<PY
import json, os, platform, subprocess, sys
def run(*cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception as error:
        return f"unavailable: {error}"
json.dump({
    "options": {"unit": $RUN_UNIT, "hil": $RUN_HIL, "build": $DO_BUILD, "repeat": $REPEAT,
                "shuffle": $SHUFFLE, "gtest_random_seed": os.environ.get("GTEST_RANDOM_SEED"),
                "coverage": $COVERAGE, "sanitize": "$SANITIZE"},
    "build_base": "$BUILD_BASE", "install_base": "$INSTALL_BASE",
    "git_revision": run("git", "-C", "$WS_ROOT", "rev-parse", "HEAD"),
    "git_dirty_files": run("git", "-C", "$WS_ROOT", "status", "--porcelain").splitlines(),
    "host": platform.uname()._asdict(), "nproc": os.cpu_count(),
    "python": sys.version, "compiler": run("c++", "--version").splitlines()[:1],
    "ros_distro": os.environ.get("ROS_DISTRO"),
    "mujoco_dir": "$BUNDLED_MUJOCO_DIR" if os.path.isdir("$BUNDLED_MUJOCO_DIR/lib") else os.environ.get("MUJOCO_DIR"),
    "cpu_budget_us": os.environ.get("LITE6_TEST_UPDATE_CPU_BUDGET_US", "1000"),
}, open(sys.argv[1], "w"), indent=2)
PY
python3 "$SCRIPTS/check_hygiene.py" snapshot --output "$ART/hygiene_baseline.json"
[[ "$SHUFFLE" -eq 1 ]] && echo "[INFO] GTest shuffle enabled with GTEST_RANDOM_SEED=$GTEST_RANDOM_SEED"

for ((iteration = 1; iteration <= REPEAT; iteration++)); do
  if [[ "$REPEAT" -gt 1 ]]; then
    ITER_DIR="$ART/iteration_$iteration"
    banner "[ITERATION $iteration/$REPEAT]"
  else
    ITER_DIR="$ART"
  fi
  mkdir -p "$ITER_DIR"
  export ROS_LOG_DIR="$ITER_DIR/ros"

  if [[ "$RUN_UNIT" -eq 1 ]]; then
    banner "[TIER 1 & 2] C++ GTest & Python Contract/SysID/HMI Suites"
    # Stale reports of renamed or removed tests must never reach the summary.
    for package in "${TEST_PACKAGES[@]}"; do
      rm -rf "$BUILD_BASE/$package/test_results" "$BUILD_BASE/$package/ament_cmake_gtest" \
        "$BUILD_BASE/$package/ament_cmake_pytest"
    done
    CTEST_ARGS=()
    [[ -n "$SANITIZE" ]] && CTEST_ARGS=(--ctest-args -L gtest)
    colcon --log-base "$LOG_BASE" test "${COLCON_JOBS[@]}" \
      --build-base "$BUILD_BASE" --install-base "$INSTALL_BASE" \
      --packages-select "${TEST_PACKAGES[@]}" "${CTEST_ARGS[@]}" \
      --event-handlers console_direct+ \
      --return-code-on-test-failure || STATUS=1
    colcon test-result --test-result-base "$BUILD_BASE" --verbose || STATUS=1
    mkdir -p "$ITER_DIR/unit_results"
    for package in "${TEST_PACKAGES[@]}"; do
      for kind in test_results ament_cmake_gtest ament_cmake_pytest; do
        if [[ -d "$BUILD_BASE/$package/$kind" ]]; then
          cp -a "$BUILD_BASE/$package/$kind" "$ITER_DIR/unit_results/${package}_$kind"
        fi
      done
    done
  fi

  if [[ "$RUN_HIL" -eq 1 ]]; then
    mkdir -p "$ITER_DIR/junit"
    banner "[TIER 3A] Live Headless MuJoCo: Debugging Stack"
    LITE6_TEST_ARTIFACT_DIR="$ITER_DIR" python3 -m pytest -c "$PYTEST_INI" -p no:cacheprovider \
      -v -s --tb=short --junitxml="$ITER_DIR/junit/test_hil_debugging_stack.xunit.xml" \
      "$HIL_DIR/test_hil_debugging_stack.py" || STATUS=1
    banner "[TIER 3B] Live Headless MuJoCo: Studio Stack"
    LITE6_TEST_ARTIFACT_DIR="$ITER_DIR" python3 -m pytest -c "$PYTEST_INI" -p no:cacheprovider \
      -v -s --tb=short --junitxml="$ITER_DIR/junit/test_hil_studio_stack.xunit.xml" \
      "$HIL_DIR/test_hil_studio_stack.py" || STATUS=1
  fi
done

if [[ "$COVERAGE" -eq 1 ]]; then
  banner "[COVERAGE] gcov (C++ production sources) and coverage.py (Python packages)"
  mkdir -p "$ART/coverage"
  python3 "$SCRIPTS/coverage_report.py" --build-base "$BUILD_BASE" \
    --source-root "$WS_ROOT/src" --output-dir "$ART/coverage" || STATUS=1
  if [[ "$RUN_UNIT" -eq 1 ]]; then
    # Re-run the offline Python suites under coverage.py (no JUnit, so not double counted).
    ROS_LOG_DIR="$ART/coverage/ros" python3 -m pytest -c "$PYTEST_INI" -p no:cacheprovider -q \
      --cov=lite6_hmi --cov=lite6_studio_hmi --cov=lite6_shm_client --cov=lite6_motion_contract \
      --cov-report=term --cov-report="json:$ART/coverage/coverage_python.json" \
      "$PYTEST_DIR" || STATUS=1
  fi
fi

banner "[SUMMARY] Per-test-case results"
python3 "$SCRIPTS/summarize_results.py" "$ART" || STATUS=1
banner "[HYGIENE] Leaked processes and test SHM"
python3 "$SCRIPTS/check_hygiene.py" verify --baseline "$ART/hygiene_baseline.json" \
  --output "$ART/hygiene_report.json" || STATUS=1

echo "============================================================"
if [[ "$STATUS" -eq 0 ]]; then
  echo "[PASS] All selected V&V test tiers passed; summary: $ART/summary.md"
else
  echo "[FAIL] Failures, flaky tests or leaks; see $ART/summary.md and $ART/runner.log"
fi
echo "============================================================"
exit "$STATUS"

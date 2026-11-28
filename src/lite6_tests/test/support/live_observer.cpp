// Test-only read-only SHM observer and planned-path oracle. Never loaded by production nodes.
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "lite6_interfaces/shm_registers.hpp"
#include "lite6_studio_planner/program_compiler.hpp"
#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>

namespace {
thread_local std::string error;
struct Reference { std::vector<double> rows; };
}

extern "C" {
const char * lite6_test_observer_error() { return error.c_str(); }

int lite6_test_read_visual(double * objects, int64_t * stamp)
{
  using namespace lite6_interfaces::shm;
  ShmHandle<StateShmSegment> handle;
  if (!objects || !stamp || !handle.open(false)) { return 0; }
  VisualStatePod pod;
  uint64_t sequence = 0;
  if (!handle->visual_state.read(pod, sequence) || !pod.valid ||
      !is_stamp_fresh(pod.published_steady_ns, steady_now_ns(), 100000000LL)) { return 0; }
  std::copy_n(pod.object_qpos, 14, objects);
  *stamp = pod.published_steady_ns;
  return 1;
}

void * lite6_test_reference_create(const char * source, const double * start)
{
  try {
    using namespace lite6_studio_planner;
    lite6_kinematics::KinematicsEngine engine;
    const auto desc = ament_index_cpp::get_package_share_directory("lite6_description");
    const auto kin = ament_index_cpp::get_package_share_directory("lite6_kinematics");
    if (!engine.load_ik_config(kin + "/config/ik_config.yaml") ||
        !engine.init_robot_model(desc + "/urdf/lite6_arm.urdf", kin + "/config/lite6.srdf") ||
        !engine.load_limits(kin + "/config/kinematic_limits.yaml")) {
      error = "Could not initialize reference kinematics"; return nullptr;
    }
    std::array<double, 6> q;
    std::copy_n(start, 6, q.begin());
    CompiledProgram program;
    std::vector<ProgramCompiler::Diagnostic> diagnostics;
    if (!ProgramCompiler(engine).compile(source, q, program, diagnostics)) {
      error = diagnostics.empty() ? "Reference compile failed" : diagnostics.front().message;
      return nullptr;
    }
    auto result = std::make_unique<Reference>();
    for (size_t b = 0; b < program.blocks.size(); ++b) {
      const auto & block = program.blocks[b];
      if (block.type != ExecutionBlockType::RIGID_TRAJECTORY) { continue; }
      for (size_t i = 0; i < block.rigid_trajectory.points.size(); ++i) {
        const auto & point = block.rigid_trajectory.points[i];
        std::copy_n(point.positions.begin(), 6, q.begin());
        const auto pose = engine.forward_pose(q);
        auto & rows = result->rows;
        rows.push_back(static_cast<double>(b));
        rows.push_back(block.sample_path_u.empty() ? static_cast<double>(i) /
          (block.rigid_trajectory.points.size() - 1) : block.sample_path_u[i]);
        rows.insert(rows.end(), q.begin(), q.end());
        for (int j = 0; j < 3; ++j) { rows.push_back(pose(j, 3)); }
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) { rows.push_back(pose(r, c)); }
        }
      }
    }
    return result.release();
  } catch (const std::exception & exception) { error = exception.what(); return nullptr; }
}
size_t lite6_test_reference_size(void * reference)
{ return static_cast<Reference *>(reference)->rows.size() / 20; }
void lite6_test_reference_copy(void * reference, double * output)
{
  const auto & rows = static_cast<Reference *>(reference)->rows;
  std::copy(rows.begin(), rows.end(), output);
}
void lite6_test_reference_destroy(void * reference) { delete static_cast<Reference *>(reference); }
}

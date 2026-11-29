#include <gtest/gtest.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "lite6_interfaces/compliance_validation.hpp"
#include "lite6_interfaces/motion_contract.hpp"
#include "lite6_interfaces/srv/splice_joint_trajectory.hpp"
#include "lite6_kinematics/kinematics_engine.hpp"
#include "lite6_studio_planner/dsl_parser.hpp"
#include "lite6_studio_planner/execution_tracking.hpp"
#include "lite6_studio_planner/program_compiler.hpp"

#include <Eigen/Geometry>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace
{

using namespace lite6_studio_planner;
using D = lite6_interfaces::msg::CompileDiagnostic;

double dur_sec(const builtin_interfaces::msg::Duration & d)
{
  return static_cast<double>(d.sec) + 1e-9 * static_cast<double>(d.nanosec);
}

// Strict UTF-8 + printable-character checker for sanitized diagnostic strings.
bool is_valid_printable_utf8(const std::string & s)
{
  size_t i = 0;
  while (i < s.size()) {
    const uint8_t c = static_cast<uint8_t>(s[i]);
    if (c < 0x80) {
      if ((c < 0x20 && c != '\t' && c != '\n') || c == 0x7F) {
        return false;
      }
      ++i;
    } else if ((c & 0xE0) == 0xC0) {
      if (i + 1 >= s.size() || (static_cast<uint8_t>(s[i + 1]) & 0xC0) != 0x80) {
        return false;
      }
      const uint32_t cp = ((c & 0x1F) << 6) | (static_cast<uint8_t>(s[i + 1]) & 0x3F);
      if (cp < 0x80) {
        return false;  // overlong
      }
      i += 2;
    } else if ((c & 0xF0) == 0xE0) {
      if (i + 2 >= s.size() ||
          (static_cast<uint8_t>(s[i + 1]) & 0xC0) != 0x80 ||
          (static_cast<uint8_t>(s[i + 2]) & 0xC0) != 0x80)
      {
        return false;
      }
      const uint32_t cp =
        ((c & 0x0F) << 12) |
        ((static_cast<uint8_t>(s[i + 1]) & 0x3F) << 6) |
        (static_cast<uint8_t>(s[i + 2]) & 0x3F);
      if (cp < 0x800 || (cp >= 0xD800 && cp <= 0xDFFF)) {
        return false;
      }
      i += 3;
    } else if ((c & 0xF8) == 0xF0) {
      if (i + 3 >= s.size() ||
          (static_cast<uint8_t>(s[i + 1]) & 0xC0) != 0x80 ||
          (static_cast<uint8_t>(s[i + 2]) & 0xC0) != 0x80 ||
          (static_cast<uint8_t>(s[i + 3]) & 0xC0) != 0x80)
      {
        return false;
      }
      const uint32_t cp =
        ((c & 0x07) << 18) |
        ((static_cast<uint8_t>(s[i + 1]) & 0x3F) << 12) |
        ((static_cast<uint8_t>(s[i + 2]) & 0x3F) << 6) |
        (static_cast<uint8_t>(s[i + 3]) & 0x3F);
      if (cp < 0x10000 || cp > 0x10FFFF) {
        return false;
      }
      i += 4;
    } else {
      return false;
    }
  }
  return true;
}

class DslCompilerSpliceFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto desc = ament_index_cpp::get_package_share_directory("lite6_description");
    const auto kin = ament_index_cpp::get_package_share_directory("lite6_kinematics");
    ASSERT_TRUE(engine_.load_ik_config(kin + "/config/ik_config.yaml"));
    ASSERT_TRUE(engine_.init_robot_model(desc + "/urdf/lite6_arm.urdf", kin + "/config/lite6.srdf"));
    ASSERT_TRUE(engine_.load_limits(kin + "/config/kinematic_limits.yaml"));
    compiler_ = std::make_unique<ProgramCompiler>(engine_);
  }

  void audit_rigid_trajectory_strict(
    const trajectory_msgs::msg::JointTrajectory & traj,
    double vel_scale_cap = 1.0,
    double acc_scale_cap = 1.0,
    double jerk_scale_cap = 1.0,
    bool expect_zero_start_time = true,
    const char * label = "traj") const
  {
    const auto & limits = engine_.get_joint_limits();
    auto ws = engine_.collision_workspace();
    const auto & pts = traj.points;
    ASSERT_GE(pts.size(), 2u) << label;
    if (expect_zero_start_time) {
      EXPECT_DOUBLE_EQ(dur_sec(pts.front().time_from_start), 0.0) << label;
    }
    for (size_t k = 0; k < pts.size(); ++k) {
      if (k > 0) {
        const double dt = dur_sec(pts[k].time_from_start) - dur_sec(pts[k - 1].time_from_start);
        EXPECT_NEAR(dt, 0.001, lite6_interfaces::contract::kTrajectorySampleSpacingTolSec)
          << label << " k=" << k;
      }
      std::array<double, 6> q{};
      for (size_t j = 0; j < 6; ++j) {
        q[j] = pts[k].positions[j];
        ASSERT_TRUE(
          std::isfinite(q[j]) &&
          std::isfinite(pts[k].velocities[j]) &&
          std::isfinite(pts[k].accelerations[j])) << label;
        EXPECT_GE(q[j], limits[j].min_pos - 1e-4) << label << " j=" << j;
        EXPECT_LE(q[j], limits[j].max_pos + 1e-4) << label << " j=" << j;
        EXPECT_LE(std::abs(pts[k].velocities[j]), limits[j].max_vel * vel_scale_cap + 2e-3)
          << label << " j=" << j;
        EXPECT_LE(std::abs(pts[k].accelerations[j]), limits[j].max_acc * acc_scale_cap + 3e-2)
          << label << " j=" << j;
        if (k > 0) {
          const double dq_fd = (pts[k].positions[j] - pts[k - 1].positions[j]) / 0.001;
          const double dv_fd = (pts[k].velocities[j] - pts[k - 1].velocities[j]) / 0.001;
          const double jerk = std::abs(pts[k].accelerations[j] - pts[k - 1].accelerations[j]) / 0.001;
          EXPECT_NEAR(dq_fd, 0.5 * (pts[k].velocities[j] + pts[k - 1].velocities[j]), 5e-3)
            << label << " k=" << k;
          EXPECT_NEAR(dv_fd, 0.5 * (pts[k].accelerations[j] + pts[k - 1].accelerations[j]), 0.5)
            << label << " k=" << k;
          EXPECT_LE(jerk, limits[j].max_jerk * jerk_scale_cap + 3.0)
            << label << " k=" << k << " j=" << j;
        }
      }
      {
        EXPECT_FALSE(engine_.check_collision(q, ws)) << label << " sample " << k;
      }
    }
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_NEAR(pts.back().velocities[j], 0.0, 1e-8) << label;
      EXPECT_NEAR(pts.back().accelerations[j], 0.0, 1e-8) << label;
    }
  }

  // Reconstruct the requested caps from the retained AST, independently of the planner audit.
  void audit_programmed_limits(const ExecutionBlock & block) const
  {
    const auto & limits = engine_.get_joint_limits();
    const auto & cart_limits = engine_.get_cartesian_limits();
    auto data = engine_.create_data_workspace();
    const auto & model = engine_.get_pin_model();
    std::array<double, 6> previous_a{};
    auto audit = [&](const auto & points) {
      ASSERT_EQ(points.size(), block.sample_locations.size());
      for (size_t k = 0; k < points.size(); ++k) {
        MotionOptions options;
        if (block.source_kind == BlockSourceKind::MOVE_PVA) {
          options = block.source_pva.options;
        } else {
          const auto statement = block.sample_locations[k].statement_index;
          auto found = std::find_if(block.source_motions.begin(), block.source_motions.end(),
            [&](const auto & motion) { return motion.loc.statement_index == statement; });
          ASSERT_NE(found, block.source_motions.end());
          options = found->options;
        }
        const auto & point = points[k];
        Vec6 q, v, a;
        for (size_t j = 0; j < 6; ++j) {
          q[j] = point.positions[j]; v[j] = point.velocities[j]; a[j] = point.accelerations[j];
          EXPECT_LE(std::abs(v[j]), limits[j].max_vel * options.vel_scale + 2e-3);
          EXPECT_LE(std::abs(a[j]), limits[j].max_acc * options.acc_scale + 3e-2);
          if (k > 0) {
            EXPECT_LE(std::abs(a[j] - previous_a[j]) / 0.001,
              limits[j].max_jerk * options.jerk_scale + 3.0);
          }
          previous_a[j] = a[j];
        }
        const bool cart = block.source_kind == BlockSourceKind::CARTESIAN_GROUP ||
          (block.source_kind == BlockSourceKind::MOVE_PVA && block.source_pva.space == SpaceType::CARTESIAN);
        if (cart) {
          Eigen::Matrix<double, 6, 6> J, dJ;
          J.setZero(); dJ.setZero();
          pinocchio::computeFrameJacobian(model, data, q, engine_.tcp_frame_id(), pinocchio::LOCAL_WORLD_ALIGNED, J);
          pinocchio::computeJointJacobiansTimeVariation(model, data, q, v);
          pinocchio::getFrameJacobianTimeVariation(model, data, engine_.tcp_frame_id(), pinocchio::LOCAL_WORLD_ALIGNED, dJ);
          const Vec6 twist = J * v;
          const Vec6 acceleration = J * a + dJ * v;
          EXPECT_LE(twist.head<3>().norm(), cart_limits.max_trans_vel * options.vel_scale + 2e-3);
          EXPECT_LE(twist.tail<3>().norm(), cart_limits.max_rot_vel * options.vel_scale + 3e-3);
          EXPECT_LE(acceleration.head<3>().norm(), cart_limits.max_trans_acc * options.acc_scale + 3e-2);
          EXPECT_LE(acceleration.tail<3>().norm(), cart_limits.max_rot_acc * options.acc_scale + 5e-2);
        }
      }
    };
    if (block.type == ExecutionBlockType::RIGID_TRAJECTORY) { audit(block.rigid_trajectory.points); }
    if (block.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY) { audit(block.impedance_goal.points); }
  }

  // Distance to the original ordered joint polyline detects shortcuts in any TCP direction.
  // At 1 ms spacing its chord error is below the 0.2 mrad acceptance allowance.
  void audit_path_fidelity(const ExecutionBlock & parent,
    const trajectory_msgs::msg::JointTrajectory & trajectory, size_t start, size_t end) const
  {
    const auto & original = parent.rigid_trajectory.points;
    ASSERT_LT(start, end);
    ASSERT_LT(end, original.size());
    double previous_progress = static_cast<double>(start);
    for (const auto & point : trajectory.points) {
      Vec6 q;
      for (size_t j = 0; j < 6; ++j) { q[j] = point.positions[j]; }
      double best = std::numeric_limits<double>::infinity();
      double progress = previous_progress;
      const size_t first = std::max(start, static_cast<size_t>(std::max(0.0, std::floor(previous_progress) - 2.0)));
      for (size_t i = first; i < end; ++i) {
        Vec6 a, b;
        for (size_t j = 0; j < 6; ++j) { a[j] = original[i].positions[j]; b[j] = original[i + 1].positions[j]; }
        const Vec6 delta = b - a;
        const double ratio = delta.squaredNorm() > 1e-20 ? std::clamp((q - a).dot(delta) / delta.squaredNorm(), 0.0, 1.0) : 0.0;
        const Vec6 candidate = a + ratio * delta;
        const double distance = (q - candidate).norm();
        if (distance < best) { best = distance; progress = i + ratio; }
      }
      EXPECT_LT(best, 2e-4) << "Original path shortcut at progress " << progress;
      // Pause endpoints lie between original ticks; resume rejoins the nearest discrete
      // reference. Permit at most one original 1 ms cell of quantization, never a segment skip.
      EXPECT_GE(progress, previous_progress - 1.0);
      previous_progress = std::max(previous_progress, progress);
      if (parent.cartesian_path && parent.sample_path_u.size() == original.size()) {
        const size_t i = std::min(end - 1, static_cast<size_t>(progress));
        const double fraction = std::clamp(progress - i, 0.0, 1.0);
        const double u = parent.sample_path_u[i] + fraction * (parent.sample_path_u[i + 1] - parent.sample_path_u[i]);
        const auto expected = parent.cartesian_path->eval_normalized(u).pose;
        std::array<double, 6> joints{};
        for (size_t j = 0; j < 6; ++j) { joints[j] = q[j]; }
        const auto actual = engine_.forward_pose(joints);
        EXPECT_LT((actual.topRightCorner<3, 1>() - expected.topRightCorner<3, 1>()).norm(), 3e-4);
        EXPECT_LT(pinocchio::log3(actual.topLeftCorner<3, 3>() * expected.topLeftCorner<3, 3>().transpose()).norm(), 3e-3);
      }
    }
  }

  void audit_compiled_program_strict(const CompiledProgram & prog) const
  {
    ASSERT_FALSE(prog.blocks.empty());
    EXPECT_EQ(prog.total_blocks, prog.blocks.size());
    const auto & limits = engine_.get_joint_limits();
    auto ws = engine_.collision_workspace();

    bool has_prev_motion = false;
    std::array<double, 6> prev_end_q = prog.initial_joints;
    uint32_t counted_samples = 0;

    for (size_t bi = 0; bi < prog.blocks.size(); ++bi) {
      const auto & blk = prog.blocks[bi];
      audit_programmed_limits(blk);
      if (blk.type == ExecutionBlockType::RIGID_TRAJECTORY) {
        if (has_prev_motion) {
          for (size_t j = 0; j < 6; ++j) {
            EXPECT_NEAR(blk.start_joints[j], prev_end_q[j], 1e-4)
              << "Inter-block joint discontinuity before block " << bi;
          }
        }
        audit_rigid_trajectory_strict(
          blk.rigid_trajectory, 1.0, 1.0, 1.0, true, ("rigid_blk_" + std::to_string(bi)).c_str());
        if (!blk.sample_path_u.empty()) {
          EXPECT_EQ(blk.sample_path_u.size(), blk.rigid_trajectory.points.size());
          for (size_t k = 1; k < blk.sample_path_u.size(); ++k) {
            EXPECT_GE(blk.sample_path_u[k], blk.sample_path_u[k - 1] - 1e-9);
          }
        }
        counted_samples += static_cast<uint32_t>(blk.rigid_trajectory.points.size());
        prev_end_q = blk.end_joints;
        has_prev_motion = true;
      } else if (blk.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY) {
        if (has_prev_motion) {
          for (size_t j = 0; j < 6; ++j) {
            EXPECT_NEAR(blk.start_joints[j], prev_end_q[j], 1e-4)
              << "Inter-block joint discontinuity before imp block " << bi;
          }
        }
        const auto & pts = blk.impedance_goal.points;
        ASSERT_GE(pts.size(), 2u) << "imp block " << bi;
        EXPECT_DOUBLE_EQ(dur_sec(pts.front().time_from_start), 0.0);
        for (size_t k = 0; k < pts.size(); ++k) {
          if (k > 0) {
            const double dt = dur_sec(pts[k].time_from_start) - dur_sec(pts[k - 1].time_from_start);
            EXPECT_NEAR(dt, 0.001, lite6_interfaces::contract::kTrajectorySampleSpacingTolSec);
          }
          EXPECT_TRUE(lite6_interfaces::valid_impedance_trajectory_gains(pts[k]));
          EXPECT_DOUBLE_EQ(pts[k].nullspace_stiffness, 0.0);
          std::array<double, 6> q{};
          for (size_t j = 0; j < 6; ++j) {
            q[j] = pts[k].positions[j];
            ASSERT_TRUE(
              std::isfinite(q[j]) &&
              std::isfinite(pts[k].velocities[j]) &&
              std::isfinite(pts[k].accelerations[j]));
            EXPECT_GE(q[j], limits[j].min_pos - 1e-4);
            EXPECT_LE(q[j], limits[j].max_pos + 1e-4);
            EXPECT_LE(std::abs(pts[k].velocities[j]), ProgramCompiler::kImpedanceJointVelocityCap + 1e-3);
            EXPECT_LE(std::abs(pts[k].accelerations[j]), limits[j].max_acc + 3e-2);
          }
          {
            EXPECT_FALSE(engine_.check_collision(q, ws)) << "imp block " << bi << " sample " << k;
          }
        }
        for (size_t j = 0; j < 6; ++j) {
          EXPECT_NEAR(pts.back().velocities[j], 0.0, 1e-8);
          EXPECT_NEAR(pts.back().accelerations[j], 0.0, 1e-8);
        }
        counted_samples += static_cast<uint32_t>(pts.size());
        prev_end_q = blk.end_joints;
        has_prev_motion = true;
      }
    }
    EXPECT_EQ(prog.total_samples_1khz, counted_samples);
  }

  lite6_kinematics::KinematicsEngine engine_;
  std::unique_ptr<ProgramCompiler> compiler_;
};

// ---------------------------------------------------------------------------
// 1. DSL Parser Security Budgets, UTF-8 Sanitization, Diagnostic Truncation,
//    Syntax & Semantic Coverage, and Full AST Inspection + Compilation
// ---------------------------------------------------------------------------
TEST_F(DslCompilerSpliceFixture, DslParserSecurityBudgetsSyntaxAndSemantics)
{
  ASTProgram ast;
  std::vector<D> diags;

  // A) Oversized source (> 256 KB) & excessive line count (> 16384 lines).
  {
    std::string huge_src(DSLParser::kMaxSourceBytes + 1024, ' ');
    EXPECT_FALSE(DSLParser::parse(huge_src, ast, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_LE(diags.size(), DSLParser::kMaxDiagnostics);

    std::string many_lines(DSLParser::kMaxSourceLines + 50, '\n');
    diags.clear();
    EXPECT_FALSE(DSLParser::parse(many_lines, ast, diags));
    ASSERT_FALSE(diags.empty());
  }

  // B) Embedded NUL, invalid UTF-8 & control bytes: explicit byte-length string (no NUL truncation!)
  //    and strict printable UTF-8 validation on all emitted diagnostics.
  {
    const char raw[] = "MoveJ(\xFF\xFE\x00\x07\x80[1,2,3,4,5,6])\n\xC0\xAF";
    const std::string binary_garbage(raw, sizeof(raw) - 1);
    ASSERT_GT(binary_garbage.size(), 25u);
    diags.clear();
    EXPECT_FALSE(DSLParser::parse(binary_garbage, ast, diags));
    ASSERT_FALSE(diags.empty());
    for (const auto & d : diags) {
      EXPECT_LE(d.command_text.size(), DSLParser::kMaxSnippetChars);
      EXPECT_LE(d.message.size(), DSLParser::kMaxDiagnosticMessageChars);
      EXPECT_TRUE(is_valid_printable_utf8(d.command_text)) << "Non-UTF8 command_text";
      EXPECT_TRUE(is_valid_printable_utf8(d.message)) << "Non-UTF8 message";
    }
  }

  // C) Diagnostic flood: BOTH lexer flood AND parser-level multi-error flood must hit
  //    kMaxDiagnostics with WARN_DIAGNOSTICS_TRUNCATED at the tail!
  {
    std::string lex_flood;
    for (int i = 0; i < 120; ++i) {
      lex_flood += "BadCommand_" + std::to_string(i) + "(@@@)\n";
    }
    diags.clear();
    EXPECT_FALSE(DSLParser::parse(lex_flood, ast, diags));
    EXPECT_LE(diags.size(), DSLParser::kMaxDiagnostics);

    // Valid tokens, semantic/syntax errors across 100 statements -> parser hits diagnostic cap!
    std::string parse_flood;
    for (int i = 0; i < 100; ++i) {
      parse_flood += "MoveJ([1.0, 2.0, 3.0])\n";  // ERR_VECTOR_DIM on every line
    }
    diags.clear();
    EXPECT_FALSE(DSLParser::parse(parse_flood, ast, diags));
    EXPECT_EQ(diags.size(), DSLParser::kMaxDiagnostics);
    EXPECT_EQ(diags.back().code, "WARN_DIAGNOSTICS_TRUNCATED");
    size_t total_bytes = 0;
    for (const auto & d : diags) {
      total_bytes += d.code.size() + d.command_text.size() + d.message.size();
    }
    EXPECT_LE(total_bytes, DSLParser::kMaxTotalDiagnosticBytes);

    // Direct byte-budget enforcement test on enforce_diagnostic_budget().
    std::vector<D> bulky;
    for (int i = 0; i < 300; ++i) {
      D d;
      d.severity = D::SEVERITY_ERROR;
      d.code = "ERR_BULK";
      d.command_text = std::string(400, 'X');
      d.message = std::string(1000, 'Y');
      bulky.push_back(std::move(d));
    }
    DSLParser::enforce_diagnostic_budget(bulky);
    EXPECT_LE(bulky.size(), DSLParser::kMaxDiagnostics);
    EXPECT_EQ(bulky.back().code, "WARN_DIAGNOSTICS_TRUNCATED");
    for (const auto & d : bulky) {
      EXPECT_LE(d.command_text.size(), DSLParser::kMaxSnippetChars);
      EXPECT_LE(d.message.size(), DSLParser::kMaxDiagnosticMessageChars);
    }
  }

  // D) Token length & statement count budgets.
  {
    const std::string long_tok = "joint " + std::string(DSLParser::kMaxTokenLength + 20, 'a') + " = [0,0,0,0,0,0]\n";
    diags.clear();
    EXPECT_FALSE(DSLParser::parse(long_tok, ast, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_TOKEN_TOO_LONG");

    std::string too_many_stmts;
    too_many_stmts.reserve((DSLParser::kMaxStatements + 5) * 16);
    for (size_t i = 0; i < DSLParser::kMaxStatements + 5; ++i) {
      too_many_stmts += "Wait(0.1)\n";
    }
    diags.clear();
    EXPECT_FALSE(DSLParser::parse(too_many_stmts, ast, diags));
    bool saw_stmt_limit = false;
    for (const auto & d : diags) {
      if (d.code == "ERR_STATEMENT_LIMIT") {
        saw_stmt_limit = true;
      }
    }
    EXPECT_TRUE(saw_stmt_limit);
  }

  // E) Semantic error matrix across symbols, poses, PVA, impedance, gripper, wait & payload.
  auto expect_parse_error = [&](const std::string & src, const std::string & expected_code) {
    ASTProgram local_ast;
    std::vector<D> local_diags;
    EXPECT_FALSE(DSLParser::parse(src, local_ast, local_diags)) << "Expected fail: " << expected_code;
    bool matched = false;
    for (const auto & d : local_diags) {
      if (d.code == expected_code) {
        matched = true;
      }
    }
    EXPECT_TRUE(matched) << "Expected code " << expected_code << ", got "
                         << (local_diags.empty() ? "<none>" : local_diags.front().code);
  };

  expect_parse_error("SetPayload(mass=1.5)\n", "ERR_PAYLOAD_RANGE");
  expect_parse_error("SetPayload(com=[0,0,0])\n", "ERR_MISSING_PAYLOAD_MASS");
  expect_parse_error("Wait(duration=-1.0)\n", "ERR_WAIT_RANGE");
  expect_parse_error("Gripper(action=INVALID)\n", "ERR_GRIPPER_ACTION");
  expect_parse_error("MoveJ(UNKNOWN_SYM)\n", "ERR_UNDEFINED_SYMBOL");
  expect_parse_error(
    "pose P = Pose(xyz=[0.24,0,0.25], rpy=[3.14,0,0])\nMoveJ(P)\n", "ERR_TYPE_MISMATCH");
  expect_parse_error("joint MoveJ = [0,0,0,0,0,0]\n", "ERR_RESERVED_KEYWORD");
  expect_parse_error("joint A = [0,0,0,0,0,0]\njoint A = [0,0,0,0,0,0]\n", "ERR_DUPLICATE_SYMBOL");
  expect_parse_error("MoveL(Pose(xyz=[0.24,0,0.25], quat=[0,0,0,0]))\n", "ERR_INVALID_QUAT");
  expect_parse_error("MoveJ([0,0,0,0,0,0], vel=2.0)\n", "ERR_VEL_SCALE_RANGE");
  expect_parse_error("MovePVA(space=JOINT) {}\n", "ERR_EMPTY_PVA");
  expect_parse_error("MovePVA(space=JOINT) { point(p=[0,0,0,0,0,0], a=[0,0,0,0,0,0]) }\n", "ERR_PVA_MISSING_VEL");
  expect_parse_error(
    "ImpedanceCartesian(kt=[2000,200,200], dt=[0.8,0.8,0.8], kr=[10,10,10], dr=[0.8,0.8,0.8]) {\n"
    "  MoveL(Pose(xyz=[0.24,0,0.2], rpy=[3.14159,0,0]))\n}\n", "ERR_IMPEDANCE_GAIN");
  expect_parse_error(
    "ImpedanceCartesian(kt=200, dt=0.8, kr=10, dr=0.8) {}\n", "ERR_EMPTY_BLOCK");
  expect_parse_error(
    "ImpedanceCartesian(kt=200, dt=0.8, kr=10, dr=0.8) { MoveJ([0,0,0,0,0,0]) }\n",
    "ERR_IMPEDANCE_SPACE");
  expect_parse_error(
    "ImpedanceCartesian(kt=200, dt=0.8, kr=10, dr=0.8) {\n"
    "  ImpedanceCartesian(kt=200, dt=0.8, kr=10, dr=0.8) {\n"
    "    MoveL(Pose(xyz=[0.24,0,0.2], rpy=[3.14159,0,0]))\n  }\n}\n",
    "ERR_INVALID_IMPEDANCE_STMT");

  // F) Valid multi-feature DSL with CRLF, comments, semicolons, deg/rad units, quat,
  //    scalar ImpedanceCartesian gains, zeta_t/zeta_r aliases, hold=true, MoveC center-angle,
  //    AND inspect parsed AST fields + compile end-to-end!
  const std::string valid_full =
    "# Header comment with CRLF\r\n"
    "joint READY = [0.0, 20.05, 57.30, 0.0, 37.24, 0.0] deg;\r\n"
    "pose P1 = Pose(xyz=[0.24, -0.06, 0.22], quat=[1.0, 0.0, 0.0, 0.0])\r\n"
    "SetPayload(mass=0.25, com=[0.0, 0.0, 0.02])\r\n"
    "MoveJ(READY, vel=0.8, acc=0.8)\r\n"
    "MoveP(P1, vel=0.7, acc=0.7)\r\n"
    "MoveC(center=[0.24, 0.0, 0.22], axis=[0.0, 0.0, 1.0], angle=90.0 deg, vel=0.6, acc=0.6)\r\n"
    "Gripper(action=OPEN, wait=true)\r\n"
    "Wait(duration=0.1)\r\n"
    "ImpedanceCartesian(kt=350, zeta_t=0.85, kr=18, zeta_r=0.8, wrench_ff=[0, 0, -4, 0, 0, 0], hold=true) {\r\n"
    "  MoveL(Pose(xyz=[0.24, 0.06, 0.17], rpy=[3.14159, 0.0, 0.0]), vel=0.4, acc=0.4)\r\n"
    "}\r\n";
  diags.clear();
  ASSERT_TRUE(DSLParser::parse(valid_full, ast, diags))
    << (diags.empty() ? "" : diags.front().message);
  ASSERT_EQ(ast.statements.size(), 7u);
  EXPECT_EQ(ast.statements[0].kind, StatementKind::SET_PAYLOAD);
  EXPECT_NEAR(ast.statements[0].payload_stmt->mass_kg, 0.25, 1e-9);
  EXPECT_EQ(ast.statements[3].motion->type, MotionCommandType::MOVE_C_CENTER_ANGLE);
  EXPECT_NEAR(ast.statements[3].motion->circle_angle_rad, M_PI / 2.0, 1e-6);
  EXPECT_EQ(ast.statements[6].kind, StatementKind::IMPEDANCE_BLOCK);
  EXPECT_NEAR(ast.statements[6].impedance_params->kt[0], 350.0, 1e-9);
  EXPECT_NEAR(ast.statements[6].impedance_params->dt[1], 0.85, 1e-9);
  EXPECT_EQ(ast.statements[6].impedance_params->end_behavior, 1U);  // hold=true
  EXPECT_DOUBLE_EQ(ast.statements[6].impedance_params->transition_time,
    lite6_interfaces::contract::kDefaultImpedanceTransitionTimeSec);

  // DSL admission and emitted goals share the controller transition contract, including zero.
  for (double value : {lite6_interfaces::contract::kMinTransitionTimeSec, 0.005,
      lite6_interfaces::contract::kMaxTransitionTimeSec}) {
    const std::string source = "ImpedanceCartesian(transition_time=" + std::to_string(value) +
      ") { MoveL(Pose(xyz=[0.24,0,0.2], rpy=[3.14159,0,0])) }\n";
    ASTProgram parsed;
    diags.clear();
    ASSERT_TRUE(DSLParser::parse(source, parsed, diags));
    ASSERT_EQ(parsed.statements.size(), 1u);
    EXPECT_DOUBLE_EQ(parsed.statements.front().impedance_params->transition_time, value);
  }
  for (const char * value : {"-0.001", "5.001", "1e999"}) {
    const std::string source = std::string("ImpedanceCartesian(transition_time=") + value +
      ") { MoveL(Pose(xyz=[0.24,0,0.2], rpy=[3.14159,0,0])) }\n";
    ASTProgram parsed;
    diags.clear();
    EXPECT_FALSE(DSLParser::parse(source, parsed, diags));
  }

  // Also compile valid_full end-to-end and strictly audit the compiled program!
  CompiledProgram full_prog;
  diags.clear();
  const std::array<double, 6> q0{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(compiler_->compile(valid_full, q0, full_prog, diags))
    << (diags.empty() ? "" : (diags.front().code + ": " + diags.front().message));
  audit_compiled_program_strict(full_prog);
  bool found_impedance = false;
  for (const auto & block : full_prog.blocks) {
    if (block.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY) {
      found_impedance = true;
      EXPECT_DOUBLE_EQ(block.impedance_goal.transition_time,
        lite6_interfaces::contract::kDefaultImpedanceTransitionTimeSec);
    }
  }
  EXPECT_TRUE(found_impedance);
  std::string explicit_zero = valid_full;
  explicit_zero.replace(explicit_zero.find("hold=true"), std::string("hold=true").size(),
    "hold=true, transition_time=0");
  diags.clear();
  ASSERT_TRUE(compiler_->compile(explicit_zero, q0, full_prog, diags));
  for (const auto & block : full_prog.blocks) {
    if (block.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY) {
      EXPECT_DOUBLE_EQ(block.impedance_goal.transition_time, 0.0);
    }
  }
}

// ---------------------------------------------------------------------------
// 2. Full 5-Stage Compilation: Multi-Mode Manipulation, Joint/Cartesian MovePVA,
//    Endpoint & True Mid-Path Stage-5 Collision Reporting & Cancellation
// ---------------------------------------------------------------------------
TEST_F(DslCompilerSpliceFixture, CompileFullProgramsPvaMidPathCollisionAndCancel)
{
  const std::array<double, 6> q0{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  // A) Full multi-mode manipulation script.
  const std::string manip_program = R"(
    joint ZERO = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    joint READY = [0.0, 0.35, 1.0, 0.0, 0.65, 0.0]
    SetPayload(mass=0.0)
    MoveJ(READY, vel=1.0, acc=1.0)
    Gripper(action=OPEN, wait=true)
    MoveL(Pose(xyz=[0.240, -0.150, 0.160], rpy=[3.14159, 0.0, 0.0]), vel=1.0, acc=1.0, blend=0.025)
    MoveL(Pose(xyz=[0.240, -0.150, 0.085], rpy=[3.14159, 0.0, 0.0]), vel=1.0, acc=1.0)
    Gripper(action=CLOSE, wait=true)
    SetPayload(mass=0.30, com=[0.0, 0.0, 0.0])
    Wait(duration=0.05)
    MoveL(Pose(xyz=[0.240, -0.150, 0.200], rpy=[3.14159, 0.0, 0.0]), vel=1.0, acc=1.0, blend=0.025)
    MoveC(
      via=Pose(xyz=[0.365, -0.015, 0.220], rpy=[3.14159, 0.0, 0.0]),
      target=Pose(xyz=[0.240, 0.120, 0.200], rpy=[3.14159, 0.0, 0.0]),
      vel=1.0, acc=1.0
    )
    ImpedanceCartesian(kt=[450, 450, 100], dt=[0.85, 0.85, 0.80], kr=[25, 25, 18], dr=[0.85, 0.85, 0.80]) {
      MoveL(Pose(xyz=[0.240, 0.120, 0.135], rpy=[3.14159, 0.0, 0.0]), vel=0.5, acc=0.5)
    }
    Gripper(action=OPEN, wait=true)
    SetPayload(mass=0.0)
    MoveL(Pose(xyz=[0.240, 0.120, 0.200], rpy=[3.14159, 0.0, 0.0]), vel=1.0, acc=1.0)
    MoveJ(ZERO, vel=1.0, acc=1.0)
  )";

  CompiledProgram prog;
  std::vector<D> diags;
  ASSERT_TRUE(compiler_->compile(manip_program, q0, prog, diags))
    << (diags.empty() ? "unknown error" : (diags.front().code + ": " + diags.front().message));
  audit_compiled_program_strict(prog);

  // Verify expected block type sequence includes payload, rigid, gripper, wait, and impedance blocks.
  int n_rigid = 0, n_imp = 0, n_grip = 0, n_wait = 0, n_pay = 0;
  for (const auto & b : prog.blocks) {
    switch (b.type) {
      case ExecutionBlockType::RIGID_TRAJECTORY: ++n_rigid; break;
      case ExecutionBlockType::IMPEDANCE_TRAJECTORY: ++n_imp; break;
      case ExecutionBlockType::GRIPPER_CMD: ++n_grip; break;
      case ExecutionBlockType::WAIT_CMD: ++n_wait; break;
      case ExecutionBlockType::PAYLOAD_CMD: ++n_pay; break;
    }
  }
  EXPECT_EQ(n_imp, 1);
  EXPECT_EQ(n_grip, 3);
  EXPECT_EQ(n_wait, 1);
  EXPECT_EQ(n_pay, 3);
  EXPECT_GE(n_rigid, 4);

  // B) Joint & Cartesian MovePVA DSL compilation (including non-zero final VA warning).
  {
    const std::string pva_script = R"(
      joint READY = [0.0, 0.35, 1.0, 0.0, 0.65, 0.0]
      MoveJ(READY, vel=0.9, acc=0.9)
      MovePVA(space=JOINT, vel=0.85, acc=0.85) {
        point(p=[0.5, 0.2, 1.3, 0.3, 0.4, -0.4], v=[0.3, -0.1, 0.2, 0.1, -0.1, -0.2])
        point(p=[0.0, 0.35, 1.0, 0.0, 0.65, 0.0], v=[0,0,0,0,0,0], a=[0,0,0,0,0,0])
      }
      MovePVA(space=CARTESIAN, vel=0.85, acc=0.85) {
        point(p=Pose(xyz=[0.24, 0.10, 0.26], rpy=[3.14159, 0.0, 0.0]), v=[0.0, 0.05, 0.0, 0, 0, 0])
        point(p=Pose(xyz=[0.24, 0.00, 0.22], rpy=[3.14159, 0.0, 0.0]), v=[0,0,0,0,0,0], a=[0,0,0,0,0,0])
      }
    )";
    CompiledProgram pva_prog;
    diags.clear();
    ASSERT_TRUE(compiler_->compile(pva_script, q0, pva_prog, diags))
      << (diags.empty() ? "" : (diags.front().code + ": " + diags.front().message));
    audit_compiled_program_strict(pva_prog);
  }

  // C) Endpoint collision (MoveJ into base) reports STAGE_COLLISION / ERR_COLLISION on line 2.
  {
    const std::string colliding_script =
      "MoveJ([0.0, 0.35, 1.0, 0.0, 0.65, 0.0], vel=0.5, acc=0.5)\n"
      "MoveJ([0.0, 1.45, 0.2, 0.0, 0.2, 0.0], vel=0.5, acc=0.5)\n";
    CompiledProgram bad_prog;
    diags.clear();
    EXPECT_FALSE(compiler_->compile(colliding_script, q0, bad_prog, diags));
    bool found_collision = false;
    for (const auto & d : diags) {
      if (d.severity == D::SEVERITY_ERROR &&
          (d.stage == D::STAGE_COLLISION || d.code == "ERR_COLLISION"))
      {
        found_collision = true;
        EXPECT_EQ(d.line_number, 2);
      }
    }
    EXPECT_TRUE(found_collision);
  }

  // D) True Stage-5 mid-path collision: rolling forearm joint4 from -3.0 rad to +3.0 rad keeps
  //    both endpoints safely elevated above the tabletop (tcp_z ~ +7.3 cm) while sweeping the wrist
  //    3.2 cm below the z = 0 tabletop at q4 = 0 -> Stage 5 dense audit rejects line 2 with ERR_COLLISION!
  {
    const std::array<double, 6> qa{0.0, 1.50, 1.95, -3.00, 1.00, 0.0};
    const std::array<double, 6> qb{0.0, 1.50, 1.95,  3.00, 1.00, 0.0};
    std::array<double, 6> qmid{};
    for (size_t j = 0; j < 6; ++j) {
      qmid[j] = 0.5 * (qa[j] + qb[j]);
    }
    ASSERT_FALSE(engine_.check_collision(qa));
    ASSERT_FALSE(engine_.check_collision(qb));
    ASSERT_TRUE(engine_.check_collision(qmid));

    const std::string midpath_collision_script =
      "MoveJ([0.0, 1.50, 1.95, -3.00, 1.00, 0.0], vel=0.8, acc=0.8)\n"
      "MoveJ([0.0, 1.50, 1.95,  3.00, 1.00, 0.0], vel=0.8, acc=0.8)\n";
    CompiledProgram bad_mid;
    diags.clear();
    EXPECT_FALSE(compiler_->compile(midpath_collision_script, q0, bad_mid, diags));
    bool found_mid_col = false;
    for (const auto & d : diags) {
      if (d.severity == D::SEVERITY_ERROR &&
          d.stage == D::STAGE_COLLISION && d.code == "ERR_COLLISION")
      {
        found_mid_col = true;
        EXPECT_EQ(d.line_number, 2);
      }
    }
    EXPECT_TRUE(found_mid_col) << (diags.empty() ? "<none>" : diags.front().code);
  }

  // E) Cooperative mid-compile cancellation returns ERR_CANCELLED.
  {
    CompiledProgram cancel_prog;
    diags.clear();
    EXPECT_FALSE(compiler_->compile(manip_program, q0, cancel_prog, diags, []() { return true; }));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_CANCELLED");
  }
}

// ---------------------------------------------------------------------------
// 3. Path-Preserving Pause Splice (1e-9 CTC Continuity, Geometric Path Fidelity,
//    Programmed Scale Limits) & Dynamic Resume Replanning (Cartesian + Joint + Deflected)
// ---------------------------------------------------------------------------
TEST_F(DslCompilerSpliceFixture, PauseSpliceContinuityPathPreservationAndDynamicResume)
{
  const std::string blended_script = R"(
    joint READY = [0.0, 0.1066, 1.1100, 0.0, 1.0034, 0.0]
    MoveL(Pose(xyz=[0.165,  0.070, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.7, acc=0.8, blend=0.025)
    MoveL(Pose(xyz=[0.335,  0.135, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.7, acc=0.8, blend=0.025)
    MoveL(Pose(xyz=[0.165,  0.200, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.7, acc=0.8, blend=0.025)
    MoveL(Pose(xyz=[0.240,  0.275, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.7, acc=0.8, blend=0.025)
    MoveC(
      via=[0.370, 0.000, 0.250],
      target=Pose(xyz=[0.240, -0.275, 0.250], rpy=[3.14159, 0.0, 0.0]),
      vel=0.7, acc=0.8, blend=0.025
    )
    MoveL(Pose(xyz=[0.165, -0.200, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.7, acc=0.8, blend=0.025)
    MoveL(Pose(xyz=[0.260,  0.000, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.7, acc=0.8)
  )";
  const std::array<double, 6> q_ready{0.0, 0.1066, 1.1100, 0.0, 1.0034, 0.0};

  CompiledProgram fast_program;
  std::vector<D> diags;
  ASSERT_TRUE(compiler_->compile(blended_script, q_ready, fast_program, diags));
  const auto & fast_block = fast_program.blocks.front();
  trajectory_msgs::msg::JointTrajectory rejected_tail;
  size_t rejected_end = 0;
  std::string rejected_error;
  const double fast_switch = std::round(fast_block.duration_sec * 0.18 * 1000.0) / 1000.0;
  EXPECT_EQ(compiler_->plan_pause_splice(fast_block, fast_switch, rejected_tail, rejected_end, rejected_error),
    ProgramCompiler::PauseSpliceStatus::FAILED);
  EXPECT_EQ(rejected_error, "No admissible fast path-preserving stop within limits; cancel braking required");
  EXPECT_TRUE(rejected_tail.points.empty());

  std::string pause_script = blended_script;
  for (size_t offset = 0; (offset = pause_script.find("vel=0.7", offset)) != std::string::npos;) {
    pause_script.replace(offset, 7, "vel=0.35");
    offset += 8;
  }
  CompiledProgram prog;
  ASSERT_TRUE(compiler_->compile(pause_script, q_ready, prog, diags))
    << (diags.empty() ? "" : diags.front().message);
  ASSERT_EQ(prog.blocks.size(), 1u);
  const auto & blk = prog.blocks.front();
  ASSERT_EQ(blk.type, ExecutionBlockType::RIGID_TRAJECTORY);

  int ok_splices = 0;
  for (const double frac : {0.10, 0.18, 0.26, 0.34, 0.42, 0.50, 0.58, 0.66, 0.74}) {
    const double t_sw = std::round(blk.duration_sec * frac * 1000.0) / 1000.0;
    trajectory_msgs::msg::JointTrajectory tail;
    size_t end_sample = 0;
    std::string err;
    const auto status = compiler_->plan_pause_splice(blk, t_sw, tail, end_sample, err);
    EXPECT_EQ(status, ProgramCompiler::PauseSpliceStatus::OK) << "frac=" << frac << " err=" << err;
    if (status != ProgramCompiler::PauseSpliceStatus::OK) { continue; }
    ++ok_splices;
    ASSERT_GE(tail.points.size(), 2u);

    // Exact 1e-9 switch continuity matching Lite6CTCController::valid_splice_request!
    const size_t parent_idx = static_cast<size_t>(std::llround(t_sw * 1000.0));
    ASSERT_LT(parent_idx, blk.rigid_trajectory.points.size());
    const auto & p_parent = blk.rigid_trajectory.points[parent_idx];
    const auto & p_tail0 = tail.points.front();
    EXPECT_NEAR(dur_sec(p_tail0.time_from_start), t_sw, 1e-9);
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_NEAR(p_tail0.positions[j], p_parent.positions[j], 1e-9);
      EXPECT_NEAR(p_tail0.velocities[j], p_parent.velocities[j], 1e-9);
      EXPECT_NEAR(p_tail0.accelerations[j], p_parent.accelerations[j], 1e-9);
    }

    // Strict 1 kHz grid, programmed kinematic limits, jerk & collision audit on splice tail.
    audit_rigid_trajectory_strict(tail, 0.35, 0.8, 1.0, false, "pause_splice_tail");
    audit_path_fidelity(blk, tail, parent_idx, std::min(end_sample + 2, blk.rigid_trajectory.points.size() - 1));

    // True geometric path-preservation check: TCP must stay on the z = 0.250 m horizontal plane!
    for (size_t k = 0; k < tail.points.size(); k += 5) {
      std::array<double, 6> qk{};
      for (size_t j = 0; j < 6; ++j) {
        qk[j] = tail.points[k].positions[j];
      }
      const Eigen::Matrix4d T = engine_.forward_pose(qk);
      EXPECT_NEAR(T(2, 3), 0.250, 2e-3) << "Path preservation z-drift at frac=" << frac << " k=" << k;
    }

    // Dynamic resume from exact pause configuration -> strictly audited!
    std::array<double, 6> q_paused{};
    for (size_t j = 0; j < 6; ++j) {
      q_paused[j] = tail.points.back().positions[j];
    }
    ExecutionBlock resumed;
    ASSERT_TRUE(compiler_->replan_remaining_block(blk, end_sample, q_paused, resumed, err))
      << "frac=" << frac << " resume err=" << err;
    audit_rigid_trajectory_strict(resumed.rigid_trajectory, 0.35, 0.8, 1.0, true, "resumed_blk");
    audit_path_fidelity(blk, resumed.rigid_trajectory, end_sample > 2 ? end_sample - 2 : 0, blk.rigid_trajectory.points.size() - 1);
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_NEAR(resumed.start_joints[j], q_paused[j], 1e-4);
      EXPECT_NEAR(resumed.end_joints[j], blk.end_joints[j], 1e-3);
    }

    // Also test resume from a slightly deflected q_actual (+0.005 rad off nominal pause pose).
    if (ok_splices == 1) {
      auto q_deflected = q_paused;
      q_deflected[0] += 0.005;
      ExecutionBlock resumed_def;
      ASSERT_TRUE(compiler_->replan_remaining_block(blk, end_sample, q_deflected, resumed_def, err))
        << "Deflected resume failed: " << err;
      audit_rigid_trajectory_strict(resumed_def.rigid_trajectory, 1.0, 1.0, 1.0, true, "resumed_def");
      EXPECT_NEAR(resumed_def.start_joints[0], q_deflected[0], 1e-4);
    }
  }
  EXPECT_EQ(ok_splices, 9);

  // Splice right near the end returns LET_FINISH.
  {
    trajectory_msgs::msg::JointTrajectory late_tail;
    size_t late_end = 0;
    std::string late_err;
    const double t_late = std::max(0.001, blk.duration_sec - 0.02);
    EXPECT_EQ(
      compiler_->plan_pause_splice(blk, t_late, late_tail, late_end, late_err),
      ProgramCompiler::PauseSpliceStatus::LET_FINISH);
  }

  // Splice on an IMPEDANCE_TRAJECTORY block must return FAILED with diagnostic reason.
  {
    const std::string imp_src = R"(
      ImpedanceCartesian(kt=300, dt=0.8, kr=15, dr=0.8) {
        MoveL(Pose(xyz=[0.24, 0.08, 0.25], rpy=[3.14159, 0.0, 0.0]), vel=0.5, acc=0.5)
      }
    )";
    CompiledProgram imp_prog;
    diags.clear();
    ASSERT_TRUE(compiler_->compile(imp_src, q_ready, imp_prog, diags));
    ASSERT_EQ(imp_prog.blocks.size(), 1u);
    ASSERT_EQ(imp_prog.blocks.front().type, ExecutionBlockType::IMPEDANCE_TRAJECTORY);

    trajectory_msgs::msg::JointTrajectory tail;
    size_t end_s = 0;
    std::string err;
    EXPECT_EQ(
      compiler_->plan_pause_splice(imp_prog.blocks.front(), 0.2, tail, end_s, err),
      ProgramCompiler::PauseSpliceStatus::FAILED);
    EXPECT_FALSE(err.empty());
  }

  // Pause splice & resume on a blended JOINT_GROUP block as well.
  {
    const std::string joint_group_src = R"(
      MoveJ([1.2, 0.25, 1.35, 0.2, 0.55, -0.2], vel=0.5, acc=0.8, blend=0.05)
      MoveJ([-0.6, 0.45, 1.55, -0.3, 0.75, 0.4], vel=0.5, acc=0.8, blend=0.05)
      MoveJ([0.4, 0.35, 1.15, 0.1, 0.60, -0.1], vel=0.5, acc=0.8)
    )";
    CompiledProgram jprog;
    diags.clear();
    ASSERT_TRUE(compiler_->compile(joint_group_src, q_ready, jprog, diags))
      << (diags.empty() ? "" : diags.front().message);
    ASSERT_EQ(jprog.blocks.size(), 1u);
    const auto & jblk = jprog.blocks.front();
    ASSERT_EQ(jblk.source_kind, BlockSourceKind::JOINT_GROUP);

    // Pick a cruise switch time inside [20%, 60%] where the arm is clearly moving (|dq| > 0.2)
    // and not peaking on a corner-blend jerk ramp.
    const auto & jpts = jblk.rigid_trajectory.points;
    size_t best_idx = jpts.size() / 4;
    double best_acc = 1e9;
    const size_t lo_idx = jpts.size() / 5;
    const size_t hi_idx = (jpts.size() * 3) / 5;
    for (size_t k = lo_idx; k < hi_idx; ++k) {
      double vmax = 0.0, amax = 0.0;
      for (size_t j = 0; j < 6; ++j) {
        vmax = std::max(vmax, std::abs(jpts[k].velocities[j]));
        amax = std::max(amax, std::abs(jpts[k].accelerations[j]));
      }
      if (vmax > 0.2 && amax < best_acc) {
        best_acc = amax;
        best_idx = k;
      }
    }
    const double t_sw = dur_sec(jpts[best_idx].time_from_start);
    trajectory_msgs::msg::JointTrajectory jtail;
    size_t jend = 0;
    std::string jerr;
    const auto jst = compiler_->plan_pause_splice(jblk, t_sw, jtail, jend, jerr);
    ASSERT_EQ(jst, ProgramCompiler::PauseSpliceStatus::OK) << jerr;
    audit_rigid_trajectory_strict(jtail, 0.5, 0.8, 1.0, false, "joint_group_splice");
    audit_path_fidelity(jblk, jtail, best_idx, std::min(jend + 2, jpts.size() - 1));
    std::array<double, 6> qp{};
    for (size_t j = 0; j < 6; ++j) {
      qp[j] = jtail.points.back().positions[j];
    }
    ExecutionBlock jres;
    ASSERT_TRUE(compiler_->replan_remaining_block(jblk, jend, qp, jres, jerr)) << jerr;
    audit_rigid_trajectory_strict(jres.rigid_trajectory, 1.0, 1.0, 1.0, true, "joint_group_resume");
  }
}

// ---------------------------------------------------------------------------
// 3b. Block Progress on the Base Timeline Across Repeated PAUSE/RESUME/STEP (Stop Tails and
//     Replanned Remainders), and Explicit Pause-Splice Outcome Reconciliation
// ---------------------------------------------------------------------------
TEST_F(DslCompilerSpliceFixture, PauseResumeProgressStaysOnBaseTimelineAndSpliceOutcomeIsExplicit)
{
  // Blended horizontal loop that ends at its start pose (like the live Preset 3 Loop 2 block).
  const std::string loop_script = R"(
    MoveL(Pose(xyz=[0.165,  0.070, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.35, acc=0.8, blend=0.025)
    MoveL(Pose(xyz=[0.335,  0.135, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.35, acc=0.8, blend=0.025)
    MoveL(Pose(xyz=[0.165,  0.200, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.35, acc=0.8, blend=0.025)
    MoveL(Pose(xyz=[0.240,  0.275, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.35, acc=0.8, blend=0.025)
    MoveC(
      via=[0.370, 0.000, 0.250],
      target=Pose(xyz=[0.240, -0.275, 0.250], rpy=[3.14159, 0.0, 0.0]),
      vel=0.35, acc=0.8, blend=0.025
    )
    MoveL(Pose(xyz=[0.165, -0.200, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.35, acc=0.8, blend=0.025)
    MoveL(Pose(xyz=[0.260,  0.000, 0.250], rpy=[3.14159, 0.0, 0.0]), vel=0.35, acc=0.8)
  )";
  const std::array<double, 6> q_ready{0.0, 0.1066, 1.1100, 0.0, 1.0034, 0.0};
  CompiledProgram prog;
  std::vector<D> diags;
  ASSERT_TRUE(compiler_->compile(loop_script, q_ready, prog, diags))
    << (diags.empty() ? "" : diags.front().message);
  ASSERT_EQ(prog.blocks.size(), 1u);
  const auto base = std::make_shared<const ExecutionBlock>(prog.blocks.front());
  ASSERT_EQ(base->type, ExecutionBlockType::RIGID_TRAJECTORY);
  const size_t n_base = base->rigid_trajectory.points.size();
  double closure = 0.0;
  for (size_t j = 0; j < 6; ++j) {
    closure = std::max(closure, std::abs(base->end_joints[j] - base->start_joints[j]));
  }
  ASSERT_LT(closure, 1e-3) << "loop must revisit its start pose at the end";

  const BlockProgressMap map(base);
  EXPECT_DOUBLE_EQ(map.at_sample(*base, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(map.at_sample(*base, static_cast<double>(n_base - 1)), 1.0);
  EXPECT_NEAR(map.at_sample(*base, 0.5 * (n_base - 1)), 0.5, 1e-12);

  auto q_of = [](const trajectory_msgs::msg::JointTrajectoryPoint & p) {
    std::array<double, 6> q{};
    for (size_t j = 0; j < 6; ++j) {
      q[j] = p.positions[j];
    }
    return q;
  };

  // Mirrors the Studio node: 50 Hz feedback mapped onto the base timeline, a floor that is
  // never lowered, and the largest backward step of the raw mapping (fidelity check).
  double floor = 0.0;
  double worst_raw_drop = 0.0;
  auto report = [&](double raw) {
    worst_raw_drop = std::max(worst_raw_drop, floor - raw);
    floor = std::max(floor, raw);
  };
  auto run_block = [&](const ExecutionBlock & exec, size_t from, size_t to) {
    for (size_t k = from; k <= to; k += 20) {
      report(map.at_sample(exec, static_cast<double>(k)));
    }
    report(map.at_sample(exec, static_cast<double>(to)));
  };
  // Returns the largest progress the old elapsed-time mapping would have shown on the tail.
  auto run_tail = [&](const ExecutionBlock & exec, double t_sw, const std::vector<double> & src) {
    const size_t n_exec = exec.rigid_trajectory.points.size();
    double old_max = 0.0;
    for (size_t k = 0; k < src.size(); k += 20) {
      const double t = t_sw + 1e-3 * static_cast<double>(k);
      const double t_path = stop_tail_source_time(src, t_sw, t);
      EXPECT_LE(t_path, t + 1e-9);
      report(map.at_sample(exec, t_path * 1000.0));
      old_max = std::max(old_max, std::min(1.0, t * 1000.0 / static_cast<double>(n_exec - 1)));
    }
    report(map.at_sample(exec, src.back() * 1000.0));
    return old_max;
  };
  auto plan_stop = [&](const ExecutionBlock & exec, double t_sw, trajectory_msgs::msg::JointTrajectory & tail,
      size_t & end_sample, std::vector<double> & src) {
    std::string err;
    const auto st = compiler_->plan_pause_splice(exec, t_sw, tail, end_sample, err, &src);
    EXPECT_EQ(st, ProgramCompiler::PauseSpliceStatus::OK) << err;
    EXPECT_EQ(src.size(), tail.points.size());
    for (size_t k = 1; k < src.size(); ++k) {
      EXPECT_GE(src[k], src[k - 1] - 1e-12);
    }
    EXPECT_NEAR(src.front(), dur_sec(tail.points.front().time_from_start), 1e-9);
    EXPECT_NEAR(src.back() * 1000.0, static_cast<double>(end_sample), 0.5 + 1e-9);
    return st == ProgramCompiler::PauseSpliceStatus::OK;
  };

  // 1) RUN, then PAUSE at 30 %: the parent runs to the switch, the retimed tail stops on the path.
  const double t1 = std::round(base->duration_sec * 0.30 * 1000.0) / 1000.0;
  trajectory_msgs::msg::JointTrajectory tail1;
  size_t end1 = 0;
  std::vector<double> src1;
  ASSERT_TRUE(plan_stop(*base, t1, tail1, end1, src1));
  run_block(*base, 0, static_cast<size_t>(std::llround(t1 * 1000.0)));
  const double old_tail_max = run_tail(*base, t1, src1);
  const double paused1 = map.at_sample(*base, static_cast<double>(end1));
  report(paused1);
  // The old elapsed-time mapping overstated the stop and then fell back at settlement.
  EXPECT_GT(old_tail_max, paused1 + 0.01);
  EXPECT_NEAR(floor, paused1, 1e-3);

  // 2) RESUME: the remainder starts where the arm stopped, on the base timeline, not at 0 %.
  ExecutionBlock rem1_blk;
  std::string err;
  ASSERT_TRUE(compiler_->replan_remaining_block(*base, end1, q_of(tail1.points.back()), rem1_blk, err)) << err;
  const auto rem1 = std::make_shared<const ExecutionBlock>(std::move(rem1_blk));
  const size_t n_rem1 = rem1->rigid_trajectory.points.size();
  EXPECT_NEAR(map.at_sample(*rem1, 0.0), paused1, 0.005);
  EXPECT_LT(1.0 / static_cast<double>(n_rem1 - 1), 0.01);  // old mapping: ~0 % of the block
  const double t2 = std::round(rem1->duration_sec * 0.35 * 1000.0) / 1000.0;
  run_block(*rem1, 0, static_cast<size_t>(std::llround(t2 * 1000.0)));

  // 3) PAUSE again inside the remainder (stop tail spliced onto the remainder).
  trajectory_msgs::msg::JointTrajectory tail2;
  size_t end2 = 0;
  std::vector<double> src2;
  ASSERT_TRUE(plan_stop(*rem1, t2, tail2, end2, src2));
  run_tail(*rem1, t2, src2);
  const double paused2 = map.at_sample(*rem1, static_cast<double>(end2));
  report(paused2);
  EXPECT_GT(paused2, paused1 + 0.05);

  // 4) STEP continuation: the second remainder finishes the block at 100 %.
  ExecutionBlock rem2_blk;
  ASSERT_TRUE(compiler_->replan_remaining_block(*rem1, end2, q_of(tail2.points.back()), rem2_blk, err)) << err;
  EXPECT_NEAR(map.at_sample(rem2_blk, 0.0), paused2, 0.005);
  run_block(rem2_blk, 0, rem2_blk.rigid_trajectory.points.size() - 1);
  EXPECT_GE(floor, 0.999);
  // The mapping itself never moves backward by more than rounding at the stop/resume seams.
  EXPECT_LT(worst_raw_drop, 0.005);

  // 5) Tail-time helper edges.
  EXPECT_DOUBLE_EQ(stop_tail_source_time(src1, t1, t1 - 0.2), t1 - 0.2);
  EXPECT_DOUBLE_EQ(stop_tail_source_time(src1, t1, t1 + 100.0), src1.back());
  EXPECT_DOUBLE_EQ(stop_tail_source_time({}, t1, t1 + 0.3), t1 + 0.3);

  // 6) On a slower copy of the loop, a stop early in the block lies within 0.01 rad of the
  //    block's FINAL pose: the removed pose test would have declared the block complete and
  //    skipped almost all of it. The explicit finished-goal record decides instead, and the
  //    preserved remainder covers the rest of the loop.
  {
    std::string slow_script = loop_script;
    for (size_t offset = 0; (offset = slow_script.find("vel=0.35, acc=0.8", offset)) != std::string::npos;) {
      slow_script.replace(offset, 17, "vel=0.15, acc=0.3");
      offset += 17;
    }
    CompiledProgram slow_prog;
    diags.clear();
    ASSERT_TRUE(compiler_->compile(slow_script, q_ready, slow_prog, diags))
      << (diags.empty() ? "" : diags.front().message);
    ASSERT_EQ(slow_prog.blocks.size(), 1u);
    const auto slow = std::make_shared<const ExecutionBlock>(slow_prog.blocks.front());
    const BlockProgressMap slow_map(slow);
    bool found = false;
    for (double t_sw = 0.01; t_sw < 0.1 && !found; t_sw += 0.005) {
      trajectory_msgs::msg::JointTrajectory tail;
      size_t end_sample = 0;
      std::string tail_err;
      if (compiler_->plan_pause_splice(*slow, t_sw, tail, end_sample, tail_err) !=
          ProgramCompiler::PauseSpliceStatus::OK)
      {
        continue;
      }
      const auto q_stop = q_of(tail.points.back());
      double end_err = 0.0;
      for (size_t j = 0; j < 6; ++j) {
        end_err = std::max(end_err, std::abs(q_stop[j] - slow->end_joints[j]));
      }
      if (end_err > 0.01 || end_sample < 10) {
        continue;
      }
      found = true;
      std::array<uint8_t, 16> goal{};
      goal[3] = 42;
      const FinishedRigidGoal record{goal, true, tail.points.front().time_from_start};
      EXPECT_EQ(
        resolve_pause_splice_outcome(std::nullopt, record, goal, tail.points.front().time_from_start),
        PauseSpliceOutcome::ADOPTED);
      EXPECT_LT(slow_map.at_sample(*slow, static_cast<double>(end_sample)), 0.05);
      ExecutionBlock rest;
      ASSERT_TRUE(compiler_->replan_remaining_block(*slow, end_sample, q_stop, rest, tail_err))
        << tail_err;
      EXPECT_GT(rest.duration_sec, 0.9 * slow->duration_sec);
      EXPECT_LT(slow_map.at_sample(rest, 0.0), 0.05);
      EXPECT_GE(slow_map.at_sample(rest, static_cast<double>(rest.rigid_trajectory.points.size() - 1)), 0.999);
      for (size_t j = 0; j < 6; ++j) {
        EXPECT_NEAR(rest.end_joints[j], slow->end_joints[j], 1e-3);
      }
    }
    EXPECT_TRUE(found) << "no early stop within 0.01 rad of the final pose";
  }

  // 7) Reconciliation matrix: only explicit outcomes correlated with goal and switch time count.
  {
    using Resp = lite6_interfaces::srv::SpliceJointTrajectory::Response;
    std::array<uint8_t, 16> goal{};
    goal[0] = 7;
    std::array<uint8_t, 16> other_goal = goal;
    other_goal[15] = 1;
    builtin_interfaces::msg::Duration sw;
    sw.sec = 1;
    sw.nanosec = 250000000u;
    builtin_interfaces::msg::Duration other_sw = sw;
    other_sw.nanosec += 1000000u;
    const FinishedRigidGoal on_tail{goal, true, sw};
    const FinishedRigidGoal completed{goal, false, builtin_interfaces::msg::Duration{}};
    const FinishedRigidGoal unrelated{other_goal, true, sw};
    const FinishedRigidGoal different_tail{goal, true, other_sw};
    const SpliceServiceReply adopted{true, Resp::RESULT_ADOPTED};
    const SpliceServiceReply withdrawn{false, Resp::RESULT_RT_TIMEOUT};
    const SpliceServiceReply rejected{false, Resp::RESULT_REJECTED_TIMING};
    const SpliceServiceReply unknown{false, Resp::RESULT_OUTCOME_UNKNOWN};
    const SpliceServiceReply inconsistent{true, Resp::RESULT_REJECTED_TIMING};
    using O = PauseSpliceOutcome;
    // A delayed reply alone decides.
    EXPECT_EQ(resolve_pause_splice_outcome(adopted, std::nullopt, goal, sw), O::ADOPTED);
    EXPECT_EQ(resolve_pause_splice_outcome(withdrawn, std::nullopt, goal, sw), O::NOT_ADOPTED);
    EXPECT_EQ(resolve_pause_splice_outcome(rejected, std::nullopt, goal, sw), O::NOT_ADOPTED);
    // A missing (or unknown) reply: the finished-goal record decides.
    EXPECT_EQ(resolve_pause_splice_outcome(std::nullopt, on_tail, goal, sw), O::ADOPTED);
    EXPECT_EQ(resolve_pause_splice_outcome(std::nullopt, completed, goal, sw), O::NOT_ADOPTED);
    EXPECT_EQ(resolve_pause_splice_outcome(unknown, on_tail, goal, sw), O::ADOPTED);
    EXPECT_EQ(resolve_pause_splice_outcome(unknown, completed, goal, sw), O::NOT_ADOPTED);
    EXPECT_EQ(resolve_pause_splice_outcome(adopted, on_tail, goal, sw), O::ADOPTED);
    EXPECT_EQ(resolve_pause_splice_outcome(withdrawn, completed, goal, sw), O::NOT_ADOPTED);
    // No correlated evidence, or contradictory evidence: unresolved.
    EXPECT_EQ(resolve_pause_splice_outcome(std::nullopt, std::nullopt, goal, sw), O::UNRESOLVED);
    EXPECT_EQ(resolve_pause_splice_outcome(unknown, std::nullopt, goal, sw), O::UNRESOLVED);
    EXPECT_EQ(resolve_pause_splice_outcome(std::nullopt, unrelated, goal, sw), O::UNRESOLVED);
    EXPECT_EQ(resolve_pause_splice_outcome(std::nullopt, different_tail, goal, sw), O::UNRESOLVED);
    EXPECT_EQ(resolve_pause_splice_outcome(adopted, different_tail, goal, sw), O::UNRESOLVED);
    EXPECT_EQ(resolve_pause_splice_outcome(withdrawn, on_tail, goal, sw), O::UNRESOLVED);
    EXPECT_EQ(resolve_pause_splice_outcome(adopted, completed, goal, sw), O::UNRESOLVED);
    EXPECT_EQ(resolve_pause_splice_outcome(inconsistent, std::nullopt, goal, sw), O::UNRESOLVED);
  }
}

// ---------------------------------------------------------------------------
// 4. Standalone ProgramCompiler APIs: plan_single_motion, verify_joint_trajectory,
//    plan_alignment_bridge & replan_block_from_start
// ---------------------------------------------------------------------------
TEST_F(DslCompilerSpliceFixture, StandaloneCompilerApisSingleMotionVerifyBridgeAndReplan)
{
  const std::array<double, 6> q_ready{0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
  const Eigen::Matrix4d T_ready = engine_.forward_pose(q_ready);
  std::vector<D> diags;

  // A) plan_single_motion across MOVE_J, MOVE_P, MOVE_L, MOVE_C_THREE_POINT & MOVE_C_CENTER_ANGLE.
  {
    auto run_single = [&](
      const MotionStatement & st, const char * label,
      trajectory_msgs::msg::JointTrajectory & traj) {
      diags.clear();
      ASSERT_TRUE(compiler_->plan_single_motion(st, q_ready, traj, diags))
        << label << ": " << (diags.empty() ? "unknown" : diags.front().message);
      audit_rigid_trajectory_strict(traj, 1.0, 1.0, 1.0, true, label);
    };

    MotionStatement mj;
    mj.type = MotionCommandType::MOVE_J;
    mj.joint_target = {0.3, 0.25, 1.15, 0.2, 0.55, -0.2};
    mj.options = {0.8, 0.8, 1.0, 0.0};
    trajectory_msgs::msg::JointTrajectory mj_traj;
    run_single(mj, "single_MoveJ", mj_traj);

    MotionStatement mp;
    mp.type = MotionCommandType::MOVE_P;
    mp.pose_target = T_ready;
    mp.pose_target(1, 3) += 0.08;
    mp.options = {0.8, 0.8, 1.0, 0.0};
    trajectory_msgs::msg::JointTrajectory mp_traj;
    run_single(mp, "single_MoveP", mp_traj);

    MotionStatement ml = mp;
    ml.type = MotionCommandType::MOVE_L;
    trajectory_msgs::msg::JointTrajectory ml_traj;
    run_single(ml, "single_MoveL", ml_traj);

    MotionStatement mc3;
    mc3.type = MotionCommandType::MOVE_C_THREE_POINT;
    mc3.pose_via = T_ready;
    mc3.pose_via(0, 3) += 0.04;
    mc3.pose_via(1, 3) += 0.05;
    mc3.pose_target = T_ready;
    mc3.pose_target(1, 3) += 0.10;
    mc3.options = {0.7, 0.7, 1.0, 0.0};
    trajectory_msgs::msg::JointTrajectory mc3_traj;
    run_single(mc3, "single_MoveC3", mc3_traj);

    MotionStatement mca;
    mca.type = MotionCommandType::MOVE_C_CENTER_ANGLE;
    mca.circle_center = T_ready.topRightCorner<3, 1>() + Eigen::Vector3d(0.0, 0.06, 0.0);
    mca.circle_axis = Eigen::Vector3d::UnitZ();
    mca.circle_angle_rad = 1.0;
    mca.options = {0.7, 0.7, 1.0, 0.0};
    trajectory_msgs::msg::JointTrajectory mca_traj;
    run_single(mca, "single_MoveCCA", mca_traj);

    // Cancellation returns ERR_CANCELLED.
    trajectory_msgs::msg::JointTrajectory cancel_traj;
    diags.clear();
    EXPECT_FALSE(compiler_->plan_single_motion(mj, q_ready, cancel_traj, diags, []() { return true; }));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_CANCELLED");

    // B) verify_joint_trajectory: valid passes; collision, velocity violation & singularity fail!
    diags.clear();
    EXPECT_TRUE(compiler_->verify_joint_trajectory(mj_traj, true, true, diags))
      << (diags.empty() ? "" : diags.front().message);

    // Inject velocity limit violation.
    auto bad_vel_traj = mj_traj;
    bad_vel_traj.points[bad_vel_traj.points.size() / 2].velocities[0] = 99.0;
    diags.clear();
    EXPECT_FALSE(compiler_->verify_joint_trajectory(bad_vel_traj, false, true, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_JOINT_VEL_LIMIT");

    // Inject colliding sample.
    auto bad_col_traj = mj_traj;
    bad_col_traj.points[bad_col_traj.points.size() / 2].positions = {0.0, 1.45, 0.2, 0.0, 0.2, 0.0};
    diags.clear();
    EXPECT_FALSE(compiler_->verify_joint_trajectory(bad_col_traj, false, false, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_COLLISION");

    // Inject wrist singularity (q5 = 0.0) with check_singularity_along_path = true -> ERR_SINGULARITY.
    auto sing_traj = mj_traj;
    for (auto & pt : sing_traj.points) {
      pt.positions = {0.0, 0.35, 1.0, 0.0, 0.0, 0.0};
      pt.velocities.assign(6, 0.0);
      pt.accelerations.assign(6, 0.0);
    }
    diags.clear();
    EXPECT_FALSE(compiler_->verify_joint_trajectory(sing_traj, true, false, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_SINGULARITY");
  }

  // C) plan_alignment_bridge: valid bridge, colliding target rejection & cancellation.
  {
    const std::array<double, 6> q_to{0.25, 0.25, 1.15, -0.2, 0.60, 0.3};
    trajectory_msgs::msg::JointTrajectory bridge;
    std::string err;
    ASSERT_TRUE(compiler_->plan_alignment_bridge(q_ready, q_to, 0.5, 0.5, bridge, err)) << err;
    audit_rigid_trajectory_strict(bridge, 0.5, 0.5, 1.0, true, "align_bridge");

    // Colliding target rejected cleanly.
    const std::array<double, 6> q_col{0.0, 1.45, 0.2, 0.0, 0.2, 0.0};
    EXPECT_FALSE(compiler_->plan_alignment_bridge(q_ready, q_col, 0.5, 0.5, bridge, err));
    EXPECT_FALSE(err.empty());

    // Cancellation rejected cleanly.
    EXPECT_FALSE(compiler_->plan_alignment_bridge(q_ready, q_to, 0.5, 0.5, bridge, err, []() { return true; }));
  }

  // D) replan_block_from_start: replan a Cartesian block from a compliantly deflected pose.
  {
    const std::string cart_src = R"(
      MoveL(Pose(xyz=[0.24, -0.05, 0.24], rpy=[3.14159, 0.0, 0.0]), vel=0.7, acc=0.7, blend=0.02)
      MoveL(Pose(xyz=[0.24,  0.08, 0.24], rpy=[3.14159, 0.0, 0.0]), vel=0.7, acc=0.7)
    )";
    CompiledProgram orig;
    diags.clear();
    ASSERT_TRUE(compiler_->compile(cart_src, q_ready, orig, diags))
      << (diags.empty() ? "" : diags.front().message);
    ASSERT_EQ(orig.blocks.size(), 1u);

    auto q_deflected = q_ready;
    q_deflected[0] += 0.03;
    q_deflected[1] -= 0.02;
    ExecutionBlock replanned;
    diags.clear();
    ASSERT_TRUE(compiler_->replan_block_from_start(orig.blocks.front(), q_deflected, replanned, diags))
      << (diags.empty() ? "" : diags.front().message);
    audit_rigid_trajectory_strict(replanned.rigid_trajectory, 1.0, 1.0, 1.0, true, "replan_from_start");
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_NEAR(replanned.start_joints[j], q_deflected[j], 1e-4);
      EXPECT_NEAR(replanned.end_joints[j], orig.blocks.front().end_joints[j], 1e-3);
    }
  }
}

// ---------------------------------------------------------------------------
// 6. DSL Diagnostic Contract Table: Every Malformed Program Reports the Exact First Error
//    Code, Stage, Line and Message, With Well-Formed Locations on Every Diagnostic
// ---------------------------------------------------------------------------
struct DiagnosticCase
{
  const char * label;
  std::string source;
  const char * code;
  uint8_t stage;
  int line;
  const char * fragment;
};

TEST(DslDiagnosticContractTest, EveryMalformedProgramReportsExactFirstError)
{
  const std::string pose = "Pose(xyz=[0.24, 0.0, 0.2], rpy=[3.14159, 0.0, 0.0])";
  const std::string point = "point(p=[0,0,0,0,0,0], dt=0.5)";
  const std::string gains = "kt=200, dt=0.8, kr=10, dr=0.8";
  const std::string inner = "{ MoveL(" + pose + ") }";
  constexpr uint8_t LEX = D::STAGE_LEX_SYNTAX;
  constexpr uint8_t SEM = D::STAGE_SEMANTIC;
  std::string many_waypoints = "MovePVA(space=JOINT) {\n";
  for (size_t i = 0; i <= DSLParser::kMaxPvaWaypointsPerStatement; ++i) {
    many_waypoints += "  " + point + "\n";
  }
  many_waypoints += "}\n";

  const std::vector<DiagnosticCase> cases = {
    // Lexer and token budgets.
    {"empty", "# only a comment\n\n", "ERR_EMPTY_PROGRAM", SEM, 1, ""},
    {"unexpected char", "Wait(0.5) $\n", "ERR_UNEXPECTED_CHAR", LEX, 1, ""},
    {"non-finite number", "Wait(1e999)\n", "ERR_INVALID_NUMBER", LEX, 1, ""},
    {"overlong number", "Wait(1." + std::string(DSLParser::kMaxTokenLength + 8, '0') + ")\n",
      "ERR_INVALID_NUMBER", LEX, 1, "maximum token length"},
    {"token budget", std::string(DSLParser::kMaxTokens + 10, ';') + "\n",
      "ERR_TOKEN_LIMIT", LEX, 1, "maximum token budget"},
    {"unknown command", "Wait(0.5)\nJump(1)\n", "ERR_UNKNOWN_COMMAND", LEX, 2, "Jump"},
    // Rigid motion arguments.
    {"acc range", "Wait(0.5)\nMoveJ([0,0,0,0,0,0], acc=1.5)\n", "ERR_ACC_SCALE_RANGE", SEM, 2, "'acc'"},
    {"jerk range", "MoveJ([0,0,0,0,0,0], jerk=0.001)\n", "ERR_JERK_SCALE_RANGE", SEM, 1, "'jerk'"},
    {"blend range", "MoveL(" + pose + ", blend=0.6)\n", "ERR_BLEND_RANGE", SEM, 1, "'blend'"},
    {"unknown option", "MoveJ([0,0,0,0,0,0], speed=0.5)\n", "ERR_UNKNOWN_PARAM", SEM, 1, "'speed'"},
    {"duplicate target", "MoveJ([0,0,0,0,0,0], target=[0,0,0,0,0,0])\n", "ERR_DUPLICATE_PARAM",
      SEM, 1, "Duplicate 'target' argument in MoveJ"},
    {"missing target", "MoveJ(vel=0.5)\n", "ERR_MISSING_TARGET", SEM, 1, "missing required 'target'"},
    {"positional after target", "MoveJ([0,0,0,0,0,0], [1,1,1,1,1,1])\n", "ERR_SYNTAX", LEX, 1,
      "Expected named option"},
    {"joint vector too long", "MoveJ([0,0,0,0,0,0,0])\n", "ERR_VECTOR_DIM", SEM, 1,
      "requires exactly 6 elements"},
    {"unknown joint unit", "MoveJ([0,0,0,0,0,0] grad)\n", "ERR_UNIT", LEX, 1, "'grad'"},
    {"joint constant as pose", "joint J = [0,0,0,0,0,0]\nMoveL(J)\n", "ERR_TYPE_MISMATCH", SEM, 2,
      "is a joint vector, not a Cartesian pose"},
    {"undefined pose", "MoveL(NOPE)\n", "ERR_UNDEFINED_SYMBOL", SEM, 1, "Undefined pose constant 'NOPE'"},
    // Pose literals.
    {"duplicate xyz", "MoveL(Pose(xyz=[0.24,0,0.2], xyz=[0.2,0,0.2], rpy=[3.14,0,0]))\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate 'xyz'"},
    {"rpy and quat", "MoveL(Pose(xyz=[0.24,0,0.2], rpy=[3.14,0,0], quat=[1,0,0,0]))\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate orientation"},
    {"rpy twice", "MoveL(Pose(xyz=[0.24,0,0.2], rpy=[3.14,0,0], rpy=[3.14,0,0]))\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate orientation"},
    {"unknown pose key", "MoveL(Pose(xyz=[0.24,0,0.2], ori=[3.14,0,0]))\n", "ERR_UNKNOWN_PARAM",
      SEM, 1, "Unknown Pose parameter 'ori'"},
    {"incomplete pose", "MoveL(Pose(xyz=[0.24,0,0.2]))\n", "ERR_INCOMPLETE_POSE", SEM, 1,
      "requires both 'xyz' and orientation"},
    {"pose out of range", "MoveL(Pose(xyz=[20,0,0.2], rpy=[3.14,0,0]))\n", "ERR_POSE_RANGE", SEM, 1,
      "[-10.0, 10.0] m"},
    {"shorthand pose unit", "MoveL([0.24,0,0.2,3.14,0,0] grad)\n", "ERR_UNIT", LEX, 1, "'grad'"},
    // Circular motion.
    {"duplicate via", "MoveC(via=[0.3,0,0.2], via=[0.3,0,0.2], target=" + pose + ")\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate 'via'"},
    {"via dimension", "MoveC(via=[0.3,0,0.2,0], target=" + pose + ")\n", "ERR_VECTOR_DIM", SEM, 1,
      "requires 3 elements"},
    {"duplicate circle target",
      "MoveC(via=[0.3,0,0.2], target=" + pose + ", target=" + pose + ")\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate 'target' parameter in MoveC"},
    {"duplicate center", "MoveC(center=[0.24,0,0.2], center=[0.24,0,0.2], axis=[0,0,1], angle=1)\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate 'center'"},
    {"duplicate axis", "MoveC(center=[0.24,0,0.2], axis=[0,0,1], axis=[0,0,1], angle=1)\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate 'axis'"},
    {"zero axis", "MoveC(center=[0.24,0,0.2], axis=[0,0,0], angle=1)\n", "ERR_ZERO_AXIS", SEM, 1,
      "cannot be zero"},
    {"duplicate angle", "MoveC(center=[0.24,0,0.2], axis=[0,0,1], angle=1, angle=1)\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate 'angle'"},
    {"zero angle", "MoveC(center=[0.24,0,0.2], axis=[0,0,1], angle=0)\n", "ERR_CIRCLE_ANGLE", SEM, 1,
      "non-zero"},
    {"angle beyond one turn", "MoveC(center=[0.24,0,0.2], axis=[0,0,1], angle=400 deg)\n",
      "ERR_CIRCLE_ANGLE", SEM, 1, "[-2*pi, 2*pi]"},
    {"angle unit", "MoveC(center=[0.24,0,0.2], axis=[0,0,1], angle=1 grad)\n", "ERR_UNIT", LEX, 1,
      "'grad'"},
    {"incomplete circle", "MoveC(center=[0.24,0,0.2], axis=[0,0,1])\n", "ERR_MOVEC_ARGS", SEM, 1,
      "either (via=..., target=...)"},
    {"mixed circle forms", "MoveC(via=[0.3,0,0.2], center=[0.24,0,0.2], axis=[0,0,1], angle=1)\n",
      "ERR_MOVEC_ARGS", SEM, 1, "either (via=..., target=...)"},
    {"duplicate target_ori",
      "MoveC(center=[0.24,0,0.2], axis=[0,0,1], angle=1, target_ori=" + pose + ", target_ori=" +
      pose + ")\n", "ERR_DUPLICATE_PARAM", SEM, 1, "Duplicate 'target_ori'"},
    // Interpolated PVA waypoints.
    {"pva space", "MovePVA(space=TOOL) { " + point + " }\n", "ERR_PVA_SPACE", SEM, 1, "'TOOL'"},
    {"pva missing space", "MovePVA(vel=0.5) { " + point + " }\n", "ERR_MISSING_SPACE", SEM, 1,
      "requires 'space=JOINT'"},
    {"pva joint in impedance",
      "ImpedanceCartesian(" + gains + ") {\n  MovePVA(space=JOINT) { " + point + " }\n}\n",
      "ERR_IMPEDANCE_SPACE", SEM, 2, "not permitted inside ImpedanceCartesian"},
    {"pva wrong keyword", "MovePVA(space=JOINT) { waypoint(p=[0,0,0,0,0,0]) }\n", "ERR_SYNTAX", LEX,
      1, "Expected 'point(...)'"},
    {"pva duplicate p", "MovePVA(space=JOINT) { point(p=[0,0,0,0,0,0], p=[0,0,0,0,0,0]) }\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "'p'"},
    {"pva duplicate v",
      "MovePVA(space=JOINT) { point(p=[0,0,0,0,0,0], v=[0,0,0,0,0,0], v=[0,0,0,0,0,0]) }\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "'v'"},
    {"pva duplicate a",
      "MovePVA(space=JOINT) { point(p=[0,0,0,0,0,0], v=[0,0,0,0,0,0], a=[0,0,0,0,0,0], "
      "a=[0,0,0,0,0,0]) }\n", "ERR_DUPLICATE_PARAM", SEM, 1, "'a'"},
    {"pva duplicate dt", "MovePVA(space=JOINT) { point(p=[0,0,0,0,0,0], dt=0.5, dt=0.5) }\n",
      "ERR_DUPLICATE_PARAM", SEM, 1, "'dt'"},
    {"pva dt range", "MovePVA(space=JOINT) { point(p=[0,0,0,0,0,0], dt=0.001) }\n", "ERR_PVA_DT", SEM,
      1, "(0.005, 120.0]"},
    {"pva unknown field", "MovePVA(space=JOINT) { point(p=[0,0,0,0,0,0], j=[0,0,0,0,0,0]) }\n",
      "ERR_UNKNOWN_PARAM", SEM, 1, "Unknown waypoint parameter 'j'"},
    {"pva missing position", "MovePVA(space=JOINT) { point(v=[0,0,0,0,0,0]) }\n",
      "ERR_MISSING_WAYPOINT_POS", SEM, 1, "missing required position"},
    {"pva waypoint budget", many_waypoints, "ERR_PVA_WAYPOINT_LIMIT", SEM,
      static_cast<int>(DSLParser::kMaxPvaWaypointsPerStatement) + 2, "maximum waypoint budget"},
    // Impedance block parameters.
    {"translation stiffness", "ImpedanceCartesian(kt=-1, dt=0.8, kr=10, dr=0.8) " + inner + "\n",
      "ERR_IMPEDANCE_GAIN", SEM, 1, ""},
    {"translation damping", "ImpedanceCartesian(kt=200, dt=5, kr=10, dr=0.8) " + inner + "\n",
      "ERR_IMPEDANCE_GAIN", SEM, 1, ""},
    {"rotation stiffness", "ImpedanceCartesian(kt=200, dt=0.8, kr=500, dr=0.8) " + inner + "\n",
      "ERR_IMPEDANCE_GAIN", SEM, 1, ""},
    {"rotation damping", "ImpedanceCartesian(kt=200, dt=0.8, kr=10, zeta_r=0) " + inner + "\n",
      "ERR_IMPEDANCE_GAIN", SEM, 1, ""},
    {"nullspace damping", "ImpedanceCartesian(" + gains + ", null_damping=-1) " + inner + "\n",
      "ERR_IMPEDANCE_GAIN", SEM, 1, ""},
    {"wrench dimension", "ImpedanceCartesian(" + gains + ", wrench_ff=[0,0,1]) " + inner + "\n",
      "ERR_SYNTAX", LEX, 1, "Expected ',' between vector elements"},
    {"wrench magnitude", "ImpedanceCartesian(" + gains + ", wrench_ff=[0,0,1e4,0,0,0]) " + inner + "\n",
      "ERR_IMPEDANCE_GAIN", SEM, 1, ""},
    {"hold boolean", "ImpedanceCartesian(" + gains + ", hold=maybe) " + inner + "\n",
      "ERR_BOOL_VALUE", SEM, 1, ""},
    {"impedance unknown key", "ImpedanceCartesian(" + gains + ", stiffness=1) " + inner + "\n",
      "ERR_UNKNOWN_PARAM", SEM, 1, "'stiffness'"},
    // Gripper, Wait and payload statements.
    {"gripper duplicate action", "Gripper(action=OPEN, action=CLOSE)\n", "ERR_DUPLICATE_PARAM", SEM,
      1, "'action'"},
    {"gripper wait boolean", "Gripper(action=OPEN, wait=maybe)\n", "ERR_BOOL_VALUE", SEM, 1, ""},
    {"gripper timeout", "Gripper(action=CLOSE, timeout=0.05)\n", "ERR_TIMEOUT_RANGE", SEM, 1, ""},
    {"gripper unknown key", "Gripper(action=OPEN, force=1)\n", "ERR_UNKNOWN_PARAM", SEM, 1, "'force'"},
    {"gripper positional action", "Gripper(SQUEEZE)\n", "ERR_GRIPPER_ACTION", SEM, 1, "SQUEEZE"},
    {"gripper missing action", "Gripper(wait=true)\n", "ERR_MISSING_ACTION", SEM, 1, ""},
    {"wait too long", "Wait(500)\n", "ERR_WAIT_RANGE", SEM, 1, ""},
    {"payload com radius", "SetPayload(mass=0.3, com=[0.5,0,0])\n", "ERR_PAYLOAD_RANGE", SEM, 1,
      "exceeds maximum 0.30 m"},
    {"payload duplicate mass", "SetPayload(mass=0.3, mass=0.2)\n", "ERR_DUPLICATE_PARAM", SEM, 1,
      "'mass'"},
    {"payload unknown key", "SetPayload(mass=0.3, inertia=1)\n", "ERR_UNKNOWN_PARAM", SEM, 1,
      "'inertia'"},
    {"payload positional range", "SetPayload(2.0)\n", "ERR_PAYLOAD_RANGE", SEM, 1, ""},
    {"payload bad argument", "SetPayload(mass=0.3, [0,0,0])\n", "ERR_SYNTAX", LEX, 1,
      "expected mass=<kg>"},
  };

  for (const auto & tc : cases) {
    SCOPED_TRACE(tc.label);
    ASTProgram ast;
    std::vector<D> diags;
    EXPECT_FALSE(DSLParser::parse(tc.source, ast, diags));
    const auto first_error = std::find_if(diags.begin(), diags.end(),
      [](const D & d) {return d.severity == D::SEVERITY_ERROR;});
    ASSERT_NE(first_error, diags.end()) << "No error diagnostic";
    EXPECT_EQ(first_error->code, tc.code) << first_error->message;
    EXPECT_EQ(first_error->stage, tc.stage) << first_error->code;
    EXPECT_EQ(first_error->line_number, tc.line) << first_error->code;
    EXPECT_NE(first_error->message.find(tc.fragment), std::string::npos)
      << "\"" << tc.fragment << "\" not in: " << first_error->message;
    const int lines = static_cast<int>(std::count(tc.source.begin(), tc.source.end(), '\n')) + 1;
    for (const auto & d : diags) {
      EXPECT_TRUE(d.severity == D::SEVERITY_ERROR || d.severity == D::SEVERITY_WARNING);
      EXPECT_GE(d.line_number, 1) << d.code;
      EXPECT_LE(d.line_number, lines) << d.code;
      EXPECT_GE(d.column_number, 1) << d.code;
      EXPECT_FALSE(d.message.empty()) << d.code;
      EXPECT_TRUE(is_valid_printable_utf8(d.message)) << d.code;
      EXPECT_TRUE(is_valid_printable_utf8(d.command_text)) << d.code;
      EXPECT_LE(d.command_text.size(), DSLParser::kMaxSnippetChars) << d.code;
    }
  }
}

// After an error the parser resynchronizes at the next statement and keeps reporting, in source
// order, so one compile shows every independent mistake; a valid line between them stays valid.
TEST(DslDiagnosticContractTest, ParserRecoversAndReportsIndependentErrorsInSourceOrder)
{
  const std::string source =
    "MoveJ([0,0,0,0,0,0], vel=2.0)\n"
    "Wait(0.5)\n"
    "Gripper(action=WIGGLE)\n"
    "MoveJ([0,0.35,1.0,0,0.65,0])\n"
    "SetPayload(mass=9)\n";
  ASTProgram ast;
  std::vector<D> diags;
  EXPECT_FALSE(DSLParser::parse(source, ast, diags));
  std::vector<std::pair<int, std::string>> errors;
  for (const auto & d : diags) {
    if (d.severity == D::SEVERITY_ERROR) {
      errors.emplace_back(d.line_number, d.code);
    }
  }
  const std::vector<std::pair<int, std::string>> expected = {
    {1, "ERR_VEL_SCALE_RANGE"}, {3, "ERR_GRIPPER_ACTION"}, {5, "ERR_PAYLOAD_RANGE"}};
  EXPECT_EQ(errors, expected);

  // The same statements without the mistakes parse cleanly into five statements.
  const std::string fixed =
    "MoveJ([0,0,0,0,0,0], vel=1.0)\n"
    "Wait(0.5)\n"
    "Gripper(action=OPEN)\n"
    "MoveJ([0,0.35,1.0,0,0.65,0])\n"
    "SetPayload(mass=0.3)\n";
  diags.clear();
  ASSERT_TRUE(DSLParser::parse(fixed, ast, diags)) << (diags.empty() ? "" : diags.front().message);
  EXPECT_EQ(ast.statements.size(), 5u);
  for (const auto & d : diags) {
    EXPECT_NE(d.severity, D::SEVERITY_ERROR) << d.code;
  }
}

}  // namespace

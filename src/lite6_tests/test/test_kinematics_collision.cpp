#include <gtest/gtest.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "lite6_kinematics/kinematics_engine.hpp"
#include "lite6_kinematics/motion_tolerances.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cfenv>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <random>
#include <regex>
#include <string>
#include <stdexcept>
#include <thread>
#include <unistd.h>
#include <vector>

namespace
{

using lite6_kinematics::IKDiagnostics;
using lite6_kinematics::IKResult;
using lite6_kinematics::KinematicsEngine;

std::string read_text(const std::string & path)
{
  std::ifstream file(path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

class TemporaryFile
{
public:
  TemporaryFile()
  {
    char pattern[] = "/tmp/lite6_kinematics_regression_XXXXXX";
    const int fd = ::mkstemp(pattern);
    if (fd < 0) {throw std::runtime_error("Cannot create regression fixture");}
    ::close(fd);
    path = pattern;
  }
  ~TemporaryFile() {std::remove(path.c_str());}
  void write(const std::string & text) const {std::ofstream(path) << text;}
  std::string path;
};

class KinematicsCollisionFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    desc_ = ament_index_cpp::get_package_share_directory("lite6_description");
    kin_ = ament_index_cpp::get_package_share_directory("lite6_kinematics");
    ASSERT_TRUE(engine_.load_ik_config(kin_ + "/config/ik_config.yaml"));
    ASSERT_TRUE(engine_.init_robot_model(desc_ + "/urdf/lite6_arm.urdf", kin_ + "/config/lite6.srdf"));
    ASSERT_TRUE(engine_.load_limits(kin_ + "/config/kinematic_limits.yaml"));
  }

  static double pose_pos_error(const Eigen::Matrix4d & a, const Eigen::Matrix4d & b)
  {
    return (a.topRightCorner<3, 1>() - b.topRightCorner<3, 1>()).norm();
  }

  static double pose_rot_error(const Eigen::Matrix4d & a, const Eigen::Matrix4d & b)
  {
    return std::abs(Eigen::AngleAxisd(a.topLeftCorner<3, 3>().transpose() * b.topLeftCorner<3, 3>()).angle());
  }

  std::string desc_;
  std::string kin_;
  KinematicsEngine engine_;
};

// ---------------------------------------------------------------------------
// 1. 1,000-Pose Randomized Workspace FK <-> IK Round-Trip (Continuous & Discrete
//    + Multi-Turn ±2pi Wrapping + Independent 8-DOF URDF FK Oracle)
// ---------------------------------------------------------------------------
TEST_F(KinematicsCollisionFixture, ThousandPoseRandomizedFkIkRoundTripAndMultiTurnWrap)
{
  // Independent oracle: verify 6-DOF planning URDF FK matches full 8-DOF dynamics URDF FK.
  pinocchio::Model dyn_model;
  pinocchio::urdf::buildModel(desc_ + "/urdf/lite6.urdf", dyn_model);
  pinocchio::Data dyn_data(dyn_model);
  const auto dyn_tcp = dyn_model.getFrameId("link_eef");
  ASSERT_LT(dyn_tcp, static_cast<pinocchio::FrameIndex>(dyn_model.nframes));
  {
    const std::array<double, 6> q_home{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const Eigen::Matrix4d T_plan = engine_.forward_pose(q_home);
    Eigen::Matrix<double, 8, 1> Q_dyn;
    Q_dyn << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.0081, 0.0081;
    pinocchio::forwardKinematics(dyn_model, dyn_data, Q_dyn);
    const auto & f = pinocchio::updateFramePlacement(dyn_model, dyn_data, dyn_tcp);
    EXPECT_LT((T_plan.topRightCorner<3, 1>() - f.translation()).norm(), 1e-12);
    EXPECT_LT(pose_rot_error(T_plan, f.toHomogeneousMatrix()), 1e-12);
    EXPECT_FALSE(engine_.check_collision(q_home));
  }

  const auto & limits = engine_.get_joint_limits();
  std::mt19937_64 rng(20261128ULL);

  int tested_valid = 0;
  int matched_exact_branch = 0;
  int multi_turn_tested = 0;
  int multi_branch_discrete = 0;
  double worst_pos_err = 0.0;
  double worst_rot_err = 0.0;
  auto ws = engine_.collision_workspace();

  // Sample across the FULL joint range (including |q| > pi on joints 1, 3, 4, 6) to test ±2pi wrapping!
  for (int attempt = 0; attempt < 12000 && tested_valid < 1000; ++attempt) {
    std::array<double, 6> q{};
    for (size_t j = 0; j < 6; ++j) {
      const double lo = limits[j].min_pos + 0.05;
      const double hi = limits[j].max_pos - 0.05;
      std::uniform_real_distribution<double> dist(lo, hi);
      q[j] = dist(rng);
    }
    if (engine_.check_collision(q, ws)) {
      continue;
    }
    if (engine_.check_singularity(q, ws.data) <= engine_.get_singularity_threshold() * 5.0) {
      continue;
    }
    if (std::abs(q[0]) > M_PI || std::abs(q[3]) > M_PI || std::abs(q[5]) > M_PI) {
      ++multi_turn_tested;
    }

    const Eigen::Matrix4d T = engine_.forward_pose(q, ws.data);

    // A) Continuous IK seeded at q: must recover the exact multi-turn branch q.
    std::vector<std::array<double, 6>> cont_sols;
    IKDiagnostics diag;
    const IKResult res = engine_.solve_optimal_ik(T, q, cont_sols, /*continuous=*/true, ws, &diag);
    ASSERT_EQ(res, IKResult::SUCCESS) << "Continuous IK failed on pose #" << tested_valid << ": " << diag.summary();
    ASSERT_FALSE(cont_sols.empty());

    const auto & best = cont_sols.front();
    double max_joint_diff = 0.0;
    for (size_t j = 0; j < 6; ++j) {
      max_joint_diff = std::max(max_joint_diff, std::abs(best[j] - q[j]));
    }
    if (max_joint_diff < 5e-3) {
      ++matched_exact_branch;
    }

    for (const auto & cand : cont_sols) {
      EXPECT_TRUE(engine_.joint_valid(cand));
      EXPECT_FALSE(engine_.check_collision(cand, ws));
      EXPECT_GT(engine_.check_singularity(cand, ws.data), engine_.get_singularity_threshold());
      const Eigen::Matrix4d T_fk = engine_.forward_pose(cand, ws.data);
      const double pe = pose_pos_error(T, T_fk);
      const double re = pose_rot_error(T, T_fk);
      worst_pos_err = std::max(worst_pos_err, pe);
      worst_rot_err = std::max(worst_rot_err, re);
      EXPECT_LT(pe, 2e-4);
      EXPECT_LT(re, 2e-3);
    }

    // B) Discrete IK (MoveP-style) with an independent zero seed: verifies multi-branch sorting & dedup.
    if (tested_valid % 4 == 0) {
      const std::array<double, 6> zero_seed{0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
      std::vector<std::array<double, 6>> disc_sols;
      const IKResult dres = engine_.solve_optimal_ik(T, zero_seed, disc_sols, /*continuous=*/false, ws, &diag);
      ASSERT_EQ(dres, IKResult::SUCCESS) << "Discrete IK failed on pose #" << tested_valid << ": " << diag.summary();
      ASSERT_FALSE(disc_sols.empty());
      if (disc_sols.size() >= 2) {
        ++multi_branch_discrete;
        // Verify strict weighted cost ordering (ik_weights from ik_config.yaml: 1.5, 1.5, 1.2, 1.0, 1.0, 0.8).
        const std::array<double, 6> w{1.5, 1.5, 1.2, 1.0, 1.0, 0.8};
        auto weighted_cost = [&](const std::array<double, 6> & s) {
          double c = 0.0;
          for (size_t j = 0; j < 6; ++j) {
            const double d = s[j] - zero_seed[j];
            c += w[j] * d * d;
          }
          return c;
        };
        for (size_t k = 1; k < disc_sols.size(); ++k) {
          EXPECT_LE(weighted_cost(disc_sols[k - 1]), weighted_cost(disc_sols[k]) + 1e-9);
        }
      }
      for (const auto & cand : disc_sols) {
        EXPECT_TRUE(engine_.joint_valid(cand));
        EXPECT_FALSE(engine_.check_collision(cand, ws));
        const Eigen::Matrix4d T_fk = engine_.forward_pose(cand, ws.data);
        EXPECT_LT(pose_pos_error(T, T_fk), 2e-4);
        EXPECT_LT(pose_rot_error(T, T_fk), 2e-3);
      }
    }
    ++tested_valid;
  }

  ASSERT_EQ(tested_valid, 1000);
  EXPECT_EQ(matched_exact_branch, 1000);
  EXPECT_GT(multi_turn_tested, 300) << "Expected substantial ±2pi multi-turn branch coverage";
  EXPECT_GT(multi_branch_discrete, 100) << "Expected multi-branch discrete sorting coverage";
  // Match production contract tolerances (kFKPositionTol = 2e-4 m, kFKRotationTol = 2e-3 rad).
  EXPECT_LT(worst_pos_err, 2e-4);
  EXPECT_LT(worst_rot_err, 2e-3);
}

// ---------------------------------------------------------------------------
// 2. All IKResult Codes, Singularity, Non-SO(3) Rejection & Quadrant-Jump Bounds
// ---------------------------------------------------------------------------
TEST_F(KinematicsCollisionFixture, AllIkResultCodesSingularityNonSo3AndQuadrantJumpBounds)
{
  const std::array<double, 6> q_ready{0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
  EXPECT_GT(engine_.check_singularity(q_ready), engine_.get_singularity_threshold() * 10.0);

  // Non-finite check_singularity must return 0.0 cleanly.
  std::array<double, 6> q_nan = q_ready;
  q_nan[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(engine_.check_singularity(q_nan), 0.0);

  // Near wrist singularity (joint5 == 0.001 rad): analytical wrist orientation is well-conditioned
  // (no atan2(0,0) quadrant flip), while sigma_min is well below threshold -> continuous IK returns
  // ERR_SINGULARITY, whereas discrete IK allows it!
  const std::array<double, 6> q_wrist_sing{0.0, 0.35, 1.0, 0.0, 0.001, 0.0};
  EXPECT_LT(engine_.check_singularity(q_wrist_sing), engine_.get_singularity_threshold());
  const Eigen::Matrix4d T_wrist_sing = engine_.forward_pose(q_wrist_sing);
  std::vector<std::array<double, 6>> sols;
  IKDiagnostics diag;
  EXPECT_EQ(
    engine_.solve_optimal_ik(T_wrist_sing, q_wrist_sing, sols, /*continuous=*/true, &diag),
    IKResult::ERR_SINGULARITY);
  EXPECT_TRUE(sols.empty());
  EXPECT_NE(diag.summary().find("singularity"), std::string::npos);
  // Discrete IK skips singularity filtering on purpose (MoveP can target singular poses).
  EXPECT_EQ(
    engine_.solve_optimal_ik(T_wrist_sing, q_wrist_sing, sols, /*continuous=*/false, &diag),
    IKResult::SUCCESS);

  // Unreachable pose (2 m away) -> ERR_NO_MATH_SOLUTION.
  Eigen::Matrix4d T_far = Eigen::Matrix4d::Identity();
  T_far.topRightCorner<3, 1>() = Eigen::Vector3d(2.0, 0.0, 0.5);
  EXPECT_EQ(engine_.solve_optimal_ik(T_far, q_ready, sols, false, &diag), IKResult::ERR_NO_MATH_SOLUTION);
  EXPECT_TRUE(sols.empty());

  // Non-finite pose matrix & non-finite q_ref -> ERR_NO_MATH_SOLUTION with input_error diagnostic.
  Eigen::Matrix4d T_nan = Eigen::Matrix4d::Identity();
  T_nan(0, 3) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(engine_.solve_optimal_ik(T_nan, q_ready, sols, false, &diag), IKResult::ERR_NO_MATH_SOLUTION);
  EXPECT_FALSE(diag.input_error.empty());
  EXPECT_FALSE(diag.summary().empty());

  const Eigen::Matrix4d T_ready = engine_.forward_pose(q_ready);
  EXPECT_EQ(engine_.solve_optimal_ik(T_ready, q_nan, sols, false, &diag), IKResult::ERR_NO_MATH_SOLUTION);
  EXPECT_FALSE(diag.input_error.empty());

  // Finite projective matrices are not valid homogeneous robot poses.
  for (int col = 0; col < 4; ++col) {
    Eigen::Matrix4d malformed = T_ready;
    malformed(3, col) += 0.1;
    EXPECT_EQ(engine_.solve_optimal_ik(malformed, q_ready, sols, false, &diag),
      IKResult::ERR_NO_MATH_SOLUTION);
    EXPECT_TRUE(sols.empty());
    EXPECT_NE(diag.input_error.find("bottom row"), std::string::npos);
  }

  // Exact shoulder-axis degeneracy must be diagnosed before any inverse-radius division.
  const auto & model = engine_.get_pin_model();
  const auto flange = model.getFrameId("link6");
  const Eigen::Matrix4d flange_to_tcp = model.frames[flange].placement.actInv(
    model.frames[engine_.tcp_frame_id()].placement).toHomogeneousMatrix();
  Eigen::Matrix4d on_axis = Eigen::Matrix4d::Identity();
  on_axis(2, 3) = 0.5;
  const Eigen::Matrix4d shoulder_target = on_axis * flange_to_tcp;
  for (bool continuous : {false, true}) {
    std::feclearexcept(FE_INVALID | FE_DIVBYZERO);
    EXPECT_EQ(engine_.solve_optimal_ik(shoulder_target, q_ready, sols, continuous, &diag),
      IKResult::ERR_SINGULARITY);
    EXPECT_EQ(std::fetestexcept(FE_INVALID | FE_DIVBYZERO), 0);
    EXPECT_TRUE(sols.empty());
    EXPECT_NE(diag.input_error.find("Shoulder-axis singularity"), std::string::npos);
  }

  // Non-SO(3) rotation matrices: reflection (det = -1), scaled (2*I), non-orthogonal.
  {
    Eigen::Matrix4d T_refl = T_ready;
    T_refl(0, 0) *= -1.0;
    T_refl(1, 0) *= -1.0;
    T_refl(2, 0) *= -1.0;
    EXPECT_EQ(engine_.solve_optimal_ik(T_refl, q_ready, sols, false, &diag), IKResult::ERR_NO_MATH_SOLUTION);
    EXPECT_FALSE(diag.input_error.empty());

    Eigen::Matrix4d T_scaled = T_ready;
    T_scaled.topLeftCorner<3, 3>() *= 2.0;
    EXPECT_EQ(engine_.solve_optimal_ik(T_scaled, q_ready, sols, false, &diag), IKResult::ERR_NO_MATH_SOLUTION);

    Eigen::Matrix4d T_skew = T_ready;
    T_skew(0, 1) += 0.25;
    EXPECT_EQ(engine_.solve_optimal_ik(T_skew, q_ready, sols, false, &diag), IKResult::ERR_NO_MATH_SOLUTION);
  }

  // Colliding target pose below tabletop (z = -0.04 m) -> ERR_LIMIT_OR_COLLISION.
  {
    Eigen::Matrix4d T_below = Eigen::Matrix4d::Identity();
    T_below.topLeftCorner<3, 3>() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
    T_below.topRightCorner<3, 1>() = Eigen::Vector3d(0.28, 0.0, -0.04);
    EXPECT_EQ(
      engine_.solve_optimal_ik(T_below, q_ready, sols, /*continuous=*/false, &diag),
      IKResult::ERR_LIMIT_OR_COLLISION);
    EXPECT_TRUE(sols.empty());
    EXPECT_NE(diag.summary().find("collision"), std::string::npos);
  }

  // Exact quadrant_jump_threshold_ (= 0.5 rad) boundary: 0.40 accepts, 0.60 rejects in continuous mode.
  {
    std::array<double, 6> q_near = q_ready;
    q_near[0] += 0.40;
    ASSERT_FALSE(engine_.check_collision(q_near));
    EXPECT_EQ(
      engine_.solve_optimal_ik(engine_.forward_pose(q_near), q_ready, sols, /*continuous=*/true, &diag),
      IKResult::SUCCESS);

    std::array<double, 6> q_jump = q_ready;
    q_jump[0] += 0.60;
    ASSERT_FALSE(engine_.check_collision(q_jump));
    EXPECT_EQ(
      engine_.solve_optimal_ik(engine_.forward_pose(q_jump), q_ready, sols, /*continuous=*/true, &diag),
      IKResult::ERR_QUADRANT_JUMP);
    EXPECT_EQ(
      engine_.solve_optimal_ik(engine_.forward_pose(q_jump), q_ready, sols, /*continuous=*/false, &diag),
      IKResult::SUCCESS);
  }
}

// ---------------------------------------------------------------------------
// 3. True Ground-Plane Collision, Self-Collision, Joint Bounds & Config Errors
// ---------------------------------------------------------------------------
TEST_F(KinematicsCollisionFixture, CoalTrueGroundAndSelfCollisionAndConfigLoaders)
{
  const std::array<double, 6> q_ready{0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
  std::string detail;
  EXPECT_FALSE(engine_.check_collision(q_ready, &detail)) << detail;
  EXPECT_TRUE(detail.empty());

  // True ground-plane penetration: pitch shoulder forward so TCP dips below z = 0 well clear of link_base.
  const std::array<double, 6> q_ground{0.0, 1.25, 1.05, 0.0, -0.20, 0.0};
  const Eigen::Matrix4d T_ground = engine_.forward_pose(q_ground);
  EXPECT_LT(T_ground(2, 3), 0.0) << "q_ground must genuinely dip TCP below z = 0";
  EXPECT_TRUE(engine_.check_collision(q_ground, &detail));
  EXPECT_NE(detail.find("ground_plane"), std::string::npos)
    << "Expected ground_plane collision, got: " << detail;

  // True self-collision (link_base): stays well above z = 0 while intersecting base.
  const std::array<double, 6> q_self{0.0, 1.45, 0.2, 0.0, 0.2, 0.0};
  EXPECT_GT(engine_.forward_pose(q_self)(2, 3), 0.05);
  EXPECT_TRUE(engine_.check_collision(q_self, &detail));
  EXPECT_EQ(detail.find("ground_plane"), std::string::npos)
    << "Expected self-collision (not ground_plane), got: " << detail;
  EXPECT_NE(detail.find("link_base"), std::string::npos) << detail;

  // Non-finite input must conservatively report collision & invalid joints.
  std::array<double, 6> q_nan = q_ready;
  q_nan[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(engine_.check_collision(q_nan, &detail));
  EXPECT_FALSE(engine_.joint_valid(q_nan));

  // joint_valid exact boundaries & custom epsilon + Cartesian/model accessors.
  const auto & lims = engine_.get_joint_limits();
  std::array<double, 6> q_bound = q_ready;
  q_bound[2] = lims[2].min_pos;
  EXPECT_TRUE(engine_.joint_valid(q_bound, 0.0));
  q_bound[2] = lims[2].min_pos - 5e-4;
  EXPECT_FALSE(engine_.joint_valid(q_bound, 1e-4));
  EXPECT_TRUE(engine_.joint_valid(q_bound, 1e-3));

  const auto & clim = engine_.get_cartesian_limits();
  EXPECT_GT(clim.max_trans_vel, 0.0);
  EXPECT_GT(clim.max_rot_acc, 0.0);
  EXPECT_LT(engine_.tcp_frame_id(), static_cast<pinocchio::FrameIndex>(engine_.get_pin_model().nframes));
  auto data_ws = engine_.create_data_workspace();
  EXPECT_LT(pose_pos_error(engine_.forward_pose(q_ready), engine_.forward_pose(q_ready, data_ws)), 1e-12);

  // Failed reloads preserve all accepted limits, including late validation failures.
  const auto saved_limits = engine_.get_joint_limits();
  const auto saved_cart = engine_.get_cartesian_limits();
  const double saved_sigma = engine_.get_singularity_threshold();
  const std::string limits_yaml = read_text(kin_ + "/config/kinematic_limits.yaml");
  ASSERT_FALSE(limits_yaml.empty());
  TemporaryFile temporary;
  auto unchanged_limits = [&]() {
    for (size_t j = 0; j < 6; ++j) {
      const auto & actual = engine_.get_joint_limits()[j];
      EXPECT_DOUBLE_EQ(actual.min_pos, saved_limits[j].min_pos);
      EXPECT_DOUBLE_EQ(actual.max_pos, saved_limits[j].max_pos);
      EXPECT_DOUBLE_EQ(actual.max_vel, saved_limits[j].max_vel);
      EXPECT_DOUBLE_EQ(actual.max_acc, saved_limits[j].max_acc);
      EXPECT_DOUBLE_EQ(actual.max_jerk, saved_limits[j].max_jerk);
    }
    EXPECT_DOUBLE_EQ(engine_.get_cartesian_limits().max_trans_vel, saved_cart.max_trans_vel);
    EXPECT_DOUBLE_EQ(engine_.get_cartesian_limits().max_trans_acc, saved_cart.max_trans_acc);
    EXPECT_DOUBLE_EQ(engine_.get_cartesian_limits().max_rot_vel, saved_cart.max_rot_vel);
    EXPECT_DOUBLE_EQ(engine_.get_cartesian_limits().max_rot_acc, saved_cart.max_rot_acc);
    EXPECT_DOUBLE_EQ(engine_.get_singularity_threshold(), saved_sigma);
  };
  const std::string changed_joints = std::regex_replace(
    limits_yaml, std::regex("max_vel:[^\\n]*"), "max_vel: 123.0");
  ASSERT_NE(changed_joints, limits_yaml);
  for (const char * key : {"max_trans_vel", "max_trans_acc", "max_rot_vel", "max_rot_acc"}) {
    for (const char * invalid : {".inf", "-.inf", ".nan", "0.0"}) {
      const std::string replacement = std::string(key) + ": " + invalid;
      temporary.write(std::regex_replace(changed_joints,
        std::regex(std::string(key) + ":[^\\n]*"), replacement));
      EXPECT_FALSE(engine_.load_limits(temporary.path)) << key << "=" << invalid;
      unchanged_limits();
    }
  }
  temporary.write(std::regex_replace(changed_joints,
    std::regex("singularity_threshold:[^\\n]*"), "singularity_threshold: .nan"));
  EXPECT_FALSE(engine_.load_limits(temporary.path));
  unchanged_limits();

  // Invalid ground dimensions and a late invalid weight cannot change the collision world.
  for (const char * invalid_ik : {
      "ground_plane: {size: [], position: []}\nik_weights: [1,1,1,1,1,1]\n",
      "ground_plane: {size: [3,3,3], position: [0,0,0]}\nik_weights: [9,8,7,6,5,0]\n"}) {
    temporary.write(invalid_ik);
    EXPECT_FALSE(engine_.load_ik_config(temporary.path));
    ASSERT_TRUE(engine_.init_robot_model(desc_ + "/urdf/lite6_arm.urdf", kin_ + "/config/lite6.srdf"));
    EXPECT_FALSE(engine_.check_collision(q_ready));
  }

  // Missing required frames fail cleanly and preserve the last valid model.
  const Eigen::Matrix4d before_bad_model = engine_.forward_pose(q_ready);
  const std::string renamed_base = std::regex_replace(
    read_text(desc_ + "/urdf/lite6_arm.urdf"), std::regex("link_base"), "renamed_base");
  ASSERT_NE(renamed_base.find("renamed_base"), std::string::npos);
  temporary.write(renamed_base);
  EXPECT_FALSE(engine_.init_robot_model(temporary.path, kin_ + "/config/lite6.srdf"));
  EXPECT_LT((engine_.forward_pose(q_ready) - before_bad_model).norm(), 1e-12);
  EXPECT_FALSE(engine_.check_collision(q_ready));

  // Negative config-loader tests on a fresh KinematicsEngine.
  {
    KinematicsEngine fresh;
    EXPECT_FALSE(fresh.load_limits("/nonexistent/kinematic_limits.yaml"));
    EXPECT_FALSE(fresh.load_ik_config("/nonexistent/ik_config.yaml"));
    EXPECT_FALSE(fresh.init_robot_model("/nonexistent/a.urdf", "/nonexistent/b.srdf"));

    const std::string tmp_bad = "/tmp/lite6_test_bad_limits_" + std::to_string(::getpid()) + ".yaml";
    {
      std::ofstream ofs(tmp_bad);
      ofs << "joint_limits:\n"
          << "  joint1: { max_vel: 3.14, max_acc: 8.0, min_pos: 1.0, max_pos: -1.0 }\n";  // missing max_jerk & inverted range
    }
    EXPECT_FALSE(fresh.load_limits(tmp_bad));
    std::remove(tmp_bad.c_str());

    const std::string tmp_bad_ik = "/tmp/lite6_test_bad_ik_" + std::to_string(::getpid()) + ".yaml";
    {
      std::ofstream ofs(tmp_bad_ik);
      ofs << "ground_plane: { size: [3.0, 3.0, -0.1], position: [0.0, 0.0, -0.05] }\n"
          << "ik_weights: [1.0, 1.0]\n";
    }
    EXPECT_FALSE(fresh.load_ik_config(tmp_bad_ik));
    std::remove(tmp_bad_ik.c_str());
  }
}

// ---------------------------------------------------------------------------
// 4. Multi-Threaded CollisionWorkspace Concurrency Stress (Distinct Per-Thread Poses)
// ---------------------------------------------------------------------------
TEST_F(KinematicsCollisionFixture, ConcurrentEightThreadKinematicsAndCollision)
{
  const auto & limits = engine_.get_joint_limits();
  const std::array<double, 6> q_hit_ground{0.0, 1.25, 1.05, 0.0, -0.20, 0.0};
  const std::array<double, 6> q_hit_self{0.0, 1.45, 0.2, 0.0, 0.2, 0.0};

  // Pre-generate distinct valid poses per thread so workers don't just query one cached pose.
  constexpr int kThreads = 8;
  constexpr int kPosesPerThread = 40;
  std::vector<std::vector<std::array<double, 6>>> thread_poses(kThreads);
  std::mt19937_64 seed_rng(13579ULL);
  auto prep_ws = engine_.collision_workspace();
  for (int t = 0; t < kThreads; ++t) {
    for (int attempt = 0; attempt < 2000 && static_cast<int>(thread_poses[t].size()) < kPosesPerThread; ++attempt) {
      std::array<double, 6> q{};
      for (size_t j = 0; j < 6; ++j) {
        std::uniform_real_distribution<double> dist(limits[j].min_pos + 0.1, limits[j].max_pos - 0.1);
        q[j] = dist(seed_rng);
      }
      if (!engine_.check_collision(q, prep_ws) &&
          engine_.check_singularity(q, prep_ws.data) > engine_.get_singularity_threshold() * 5.0)
      {
        thread_poses[t].push_back(q);
      }
    }
    ASSERT_EQ(static_cast<int>(thread_poses[t].size()), kPosesPerThread);
  }

  std::atomic<int> failures{0};
  std::vector<std::thread> workers;
  workers.reserve(kThreads);
  for (int t = 0; t < kThreads; ++t) {
    workers.emplace_back([&, t]() {
      auto ws = engine_.collision_workspace();
      for (int iter = 0; iter < 5; ++iter) {
        for (const auto & q : thread_poses[t]) {
          if (engine_.check_collision(q, ws)) {
            failures.fetch_add(1);
          }
          if (!engine_.check_collision(q_hit_ground, ws) || !engine_.check_collision(q_hit_self, ws)) {
            failures.fetch_add(1);
          }
          const Eigen::Matrix4d T = engine_.forward_pose(q, ws.data);
          std::vector<std::array<double, 6>> sols;
          if (engine_.solve_optimal_ik(T, q, sols, true, ws) != IKResult::SUCCESS || sols.empty()) {
            failures.fetch_add(1);
          } else if (pose_pos_error(T, engine_.forward_pose(sols.front(), ws.data)) > 2e-4) {
            failures.fetch_add(1);
          }
        }
      }
    });
  }
  for (auto & th : workers) {
    th.join();
  }
  EXPECT_EQ(failures.load(), 0);
}

}  // namespace

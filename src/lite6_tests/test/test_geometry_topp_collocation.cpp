#include <gtest/gtest.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "lite6_kinematics/kinematics_engine.hpp"
#include "lite6_studio_planner/cartesian_collocation_solver.hpp"
#include "lite6_studio_planner/curve_geometry.hpp"
#include "lite6_studio_planner/topp_jerk_solver.hpp"

#include <Eigen/Geometry>
#include <pinocchio/spatial/explog.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace
{

using namespace lite6_studio_planner;

Eigen::Matrix4d make_pose(double x, double y, double z, double roll, double pitch, double yaw)
{
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  Eigen::AngleAxisd rz(yaw, Eigen::Vector3d::UnitZ());
  Eigen::AngleAxisd ry(pitch, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd rx(roll, Eigen::Vector3d::UnitX());
  T.topLeftCorner<3, 3>() = (rz * ry * rx).toRotationMatrix();
  T.topRightCorner<3, 1>() = Eigen::Vector3d(x, y, z);
  return T;
}

void verify_cartesian_path_fd(
  const CartesianPath & path, int n_samples = 40, bool check_psss = true)
{
  const double du = 1e-5;
  const auto boundaries = path.piece_boundaries();
  for (int i = 1; i < n_samples; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(n_samples);
    bool near_seam = false;
    for (double b : boundaries) {
      if (std::abs(u - b) < 2e-4) {
        near_seam = true;
      }
    }
    if (near_seam || u <= 2e-4 || u >= 1.0 - 2e-4) {
      continue;
    }
    const CartesianSample sm = path.eval_normalized(u - du);
    const CartesianSample s0 = path.eval_normalized(u);
    const CartesianSample sp = path.eval_normalized(u + du);

    const Eigen::Vector3d fd_ps =
      (sp.pose.topRightCorner<3, 1>() - sm.pose.topRightCorner<3, 1>()) / (2.0 * du);
    const Eigen::Vector3d fd_pss = (sp.p_s - sm.p_s) / (2.0 * du);
    const Eigen::Vector3d fd_psss = (sp.p_ss - sm.p_ss) / (2.0 * du);
    const Eigen::Vector3d fd_ws =
      pinocchio::log3(
        sp.pose.topLeftCorner<3, 3>() * sm.pose.topLeftCorner<3, 3>().transpose()) / (2.0 * du);
    const Eigen::Vector3d fd_wss = (sp.w_s - sm.w_s) / (2.0 * du);

    EXPECT_NEAR((fd_ps - s0.p_s).norm(), 0.0, 2e-4) << "u=" << u;
    EXPECT_NEAR((fd_pss - s0.p_ss).norm(), 0.0, 5e-3) << "u=" << u;
    if (check_psss) {
      EXPECT_NEAR((fd_psss - s0.p_sss).norm(), 0.0, 1e-1) << "u=" << u;
    }
    EXPECT_NEAR((fd_ws - s0.w_s).norm(), 0.0, 5e-4) << "u=" << u;
    EXPECT_NEAR((fd_wss - s0.w_ss).norm(), 0.0, 1e-2) << "u=" << u;
  }
}

class GeometryToppCollocationFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto desc = ament_index_cpp::get_package_share_directory("lite6_description");
    const auto kin = ament_index_cpp::get_package_share_directory("lite6_kinematics");
    ASSERT_TRUE(engine_.load_ik_config(kin + "/config/ik_config.yaml"));
    ASSERT_TRUE(engine_.init_robot_model(desc + "/urdf/lite6_arm.urdf", kin + "/config/lite6.srdf"));
    ASSERT_TRUE(engine_.load_limits(kin + "/config/kinematic_limits.yaml"));
  }

  lite6_kinematics::KinematicsEngine engine_;
};

// ---------------------------------------------------------------------------
// 1. CompositeCartesianPath: MoveL, MoveC (3-Point & Center-Angle), C^2 Seam
//    Continuity, Full Restricted Scaling, Warnings & Geometric Error Codes
// ---------------------------------------------------------------------------
TEST_F(GeometryToppCollocationFixture, CompositeCartesianPathPrimitivesBlendingAndErrors)
{
  const Eigen::Matrix4d p0 = make_pose(0.24, -0.15, 0.25, M_PI, 0.0, 0.0);
  const Eigen::Matrix4d p1 = make_pose(0.24, 0.05, 0.25, M_PI, 0.15, 0.2);
  const Eigen::Matrix4d p2 = make_pose(0.32, 0.15, 0.28, M_PI, -0.1, -0.2);
  const Eigen::Matrix4d p_via = make_pose(0.35, 0.0, 0.28, M_PI, 0.0, 0.0);
  const Eigen::Matrix4d p3 = make_pose(0.24, -0.10, 0.28, M_PI, 0.0, 0.0);

  std::vector<MotionStatement> stmts(4);
  stmts[0].loc = {1, 1, 0, "MoveL1"};
  stmts[0].type = MotionCommandType::MOVE_L;
  stmts[0].pose_target = p1;
  stmts[0].options = {0.8, 0.8, 1.0, 0.03};

  stmts[1].loc = {2, 1, 1, "MoveL2"};
  stmts[1].type = MotionCommandType::MOVE_L;
  stmts[1].pose_target = p2;
  stmts[1].options = {0.8, 0.8, 1.0, 0.03};

  stmts[2].loc = {3, 1, 2, "MoveC3pt"};
  stmts[2].type = MotionCommandType::MOVE_C_THREE_POINT;
  stmts[2].pose_via = p_via;
  stmts[2].pose_target = p3;
  stmts[2].options = {0.8, 0.8, 1.0, 0.02};

  // Center-angle arc with negative angle and explicit target orientation.
  stmts[3].loc = {4, 1, 3, "MoveCCA"};
  stmts[3].type = MotionCommandType::MOVE_C_CENTER_ANGLE;
  stmts[3].circle_center = Eigen::Vector3d(0.24, -0.02, 0.28);
  stmts[3].circle_axis = Eigen::Vector3d(0.0, 0.0, 1.0);
  stmts[3].circle_angle_rad = -1.2 * M_PI;  // > pi arc in negative direction
  stmts[3].has_explicit_target_ori = true;
  stmts[3].circle_target_rot = make_pose(0, 0, 0, M_PI, 0.1, 0.1).topLeftCorner<3, 3>();
  stmts[3].options = {0.7, 0.7, 1.0, 0.0};

  CompositeCartesianPath path;
  SourceLocation err_loc;
  std::string err_code, err_msg;
  std::vector<BlendWarning> warnings;
  ASSERT_TRUE(path.build(p0, stmts, err_loc, err_code, err_msg, &warnings))
    << err_code << ": " << err_msg;
  EXPECT_GT(path.total_length(), 0.5);

  verify_cartesian_path_fd(path, 50);

  // Strict C^2 seam continuity across every internal piece boundary (p, R, p_s, p_ss, w_s, w_ss).
  const auto boundaries = path.piece_boundaries();
  ASSERT_FALSE(boundaries.empty());
  for (double b : boundaries) {
    if (b <= 1e-4 || b >= 1.0 - 1e-4) {
      continue;
    }
    const CartesianSample sl = path.eval_normalized(b - 1e-7);
    const CartesianSample sr = path.eval_normalized(b + 1e-7);
    EXPECT_LT((sl.pose.topRightCorner<3, 1>() - sr.pose.topRightCorner<3, 1>()).norm(), 1e-5) << "b=" << b;
    EXPECT_LT(pinocchio::log3(sl.pose.topLeftCorner<3, 3>() * sr.pose.topLeftCorner<3, 3>().transpose()).norm(), 1e-4) << "b=" << b;
    EXPECT_LT((sl.p_s - sr.p_s).norm(), 1e-3) << "b=" << b;
    EXPECT_LT((sl.p_ss - sr.p_ss).norm(), 5e-2) << "b=" << b;
    EXPECT_LT((sl.w_s - sr.w_s).norm(), 1e-3) << "b=" << b;
    EXPECT_LT((sl.w_ss - sr.w_ss).norm(), 5e-2) << "b=" << b;
  }

  // Restricted sub-path [u_start, 1]: verify total_length, pose, rotation, exact chain-rule
  // derivative scaling (span, span^2, span^3), and mapped piece_boundaries.
  const double u_start = 0.37;
  const double span = 1.0 - u_start;
  const CompositeCartesianPath sub = path.restricted(u_start);
  EXPECT_NEAR(sub.total_length(), span * path.total_length(), 1e-9);
  for (int k = 1; k < 10; ++k) {
    const double v = static_cast<double>(k) / 10.0;
    const double u_parent = u_start + span * v;
    const CartesianSample sp = path.eval_normalized(u_parent);
    const CartesianSample ss = sub.eval_normalized(v);
    EXPECT_LT((sp.pose.topRightCorner<3, 1>() - ss.pose.topRightCorner<3, 1>()).norm(), 1e-7);
    EXPECT_LT(pinocchio::log3(sp.pose.topLeftCorner<3, 3>() * ss.pose.topLeftCorner<3, 3>().transpose()).norm(), 1e-7);
    EXPECT_LT((ss.p_s - span * sp.p_s).norm(), 1e-5);
    EXPECT_LT((ss.p_ss - span * span * sp.p_ss).norm(), 1e-4);
    EXPECT_LT((ss.p_sss - span * span * span * sp.p_sss).norm(), 1e-3);
    EXPECT_LT((ss.w_s - span * sp.w_s).norm(), 1e-5);
    EXPECT_LT((ss.w_ss - span * span * sp.w_ss).norm(), 1e-4);
  }
  const auto sub_bounds = sub.piece_boundaries();
  for (double sb : sub_bounds) {
    EXPECT_GT(sb, 0.0);
    EXPECT_LT(sb, 1.0);
  }

  // Pure-rotation MoveL (zero translation, non-zero rotation) builds cleanly.
  {
    MotionStatement rot_only;
    rot_only.loc = {10, 1, 0, "RotOnly"};
    rot_only.type = MotionCommandType::MOVE_L;
    rot_only.pose_target = make_pose(0.24, -0.15, 0.25, M_PI, 0.0, 0.5);
    rot_only.options = {0.8, 0.8, 1.0, 0.0};
    CompositeCartesianPath rot_path;
    ASSERT_TRUE(rot_path.build(p0, {rot_only}, err_loc, err_code, err_msg)) << err_code << ": " << err_msg;
    EXPECT_GT(rot_path.total_length(), 0.0);
    verify_cartesian_path_fd(rot_path, 20);
  }

  // Warnings: WARN_BLEND_CLAMPED & WARN_BLEND_IGNORED.
  {
    auto clamped_stmts = stmts;
    clamped_stmts[0].options.blend_radius = 0.50;
    warnings.clear();
    CompositeCartesianPath cp;
    ASSERT_TRUE(cp.build(p0, clamped_stmts, err_loc, err_code, err_msg, &warnings));
    bool saw_clamped = false;
    for (const auto & w : warnings) {
      if (w.code == "WARN_BLEND_CLAMPED") {
        saw_clamped = true;
      }
    }
    EXPECT_TRUE(saw_clamped);

    // Blended MoveL followed by a zero-length terminal MoveL emits WARN_BLEND_IGNORED.
    std::vector<MotionStatement> ign_stmts(2);
    ign_stmts[0].loc = {1, 1, 0, "Move1"};
    ign_stmts[0].type = MotionCommandType::MOVE_L;
    ign_stmts[0].pose_target = make_pose(0.24, 0.05, 0.25, M_PI, 0.0, 0.0);
    ign_stmts[0].options = {0.8, 0.8, 1.0, 0.02};
    ign_stmts[1].loc = {2, 1, 1, "ZeroLen"};
    ign_stmts[1].type = MotionCommandType::MOVE_L;
    ign_stmts[1].pose_target = ign_stmts[0].pose_target;
    ign_stmts[1].options = {0.8, 0.8, 1.0, 0.0};
    warnings.clear();
    CompositeCartesianPath ip;
    ASSERT_TRUE(ip.build(p0, ign_stmts, err_loc, err_code, err_msg, &warnings));
    bool saw_ignored = false;
    for (const auto & w : warnings) {
      if (w.code == "WARN_BLEND_IGNORED") {
        saw_ignored = true;
      }
    }
    EXPECT_TRUE(saw_ignored);
  }

  // Geometric error codes: ERR_EMPTY_PATH, ERR_DEGENERATE_CIRCLE, ERR_COLLINEAR_CIRCLE,
  // ERR_CIRCLE_RADIUS, ERR_CIRCLE_CENTER_COINCIDENT, ERR_BLEND_REVERSAL.
  {
    CompositeCartesianPath bad;
    EXPECT_FALSE(bad.build(p0, {}, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_EMPTY_PATH");

    MotionStatement degen;
    degen.type = MotionCommandType::MOVE_C_THREE_POINT;
    degen.pose_via = p0;
    degen.pose_target = p0;
    EXPECT_FALSE(bad.build(p0, {degen}, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_DEGENERATE_CIRCLE");

    MotionStatement collin;
    collin.type = MotionCommandType::MOVE_C_THREE_POINT;
    collin.pose_via = make_pose(0.24, -0.05, 0.25, M_PI, 0.0, 0.0);
    collin.pose_target = make_pose(0.24, 0.05, 0.25, M_PI, 0.0, 0.0);
    EXPECT_FALSE(bad.build(p0, {collin}, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_COLLINEAR_CIRCLE");

    // Near-flat arc with tiny transverse offset (non-collinear, R ~ 125 m > 50 m) -> ERR_CIRCLE_RADIUS.
    MotionStatement huge_rad;
    huge_rad.type = MotionCommandType::MOVE_C_THREE_POINT;
    huge_rad.pose_via = make_pose(0.24 + 1e-5, -0.10, 0.25, M_PI, 0.0, 0.0);
    huge_rad.pose_target = make_pose(0.24, -0.05, 0.25, M_PI, 0.0, 0.0);
    EXPECT_FALSE(bad.build(p0, {huge_rad}, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_CIRCLE_RADIUS");

    MotionStatement coinc_center;
    coinc_center.type = MotionCommandType::MOVE_C_CENTER_ANGLE;
    coinc_center.circle_center = p0.topRightCorner<3, 1>();
    coinc_center.circle_axis = Eigen::Vector3d::UnitZ();
    coinc_center.circle_angle_rad = 1.0;
    EXPECT_FALSE(bad.build(p0, {coinc_center}, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_CIRCLE_CENTER_COINCIDENT");

    // 180-degree blended reversal rejected with ERR_BLEND_REVERSAL.
    std::vector<MotionStatement> rev(2);
    rev[0].type = MotionCommandType::MOVE_L;
    rev[0].pose_target = make_pose(0.24, 0.05, 0.25, M_PI, 0.0, 0.0);
    rev[0].options = {0.8, 0.8, 1.0, 0.02};
    rev[1].type = MotionCommandType::MOVE_L;
    rev[1].pose_target = p0;
    rev[1].options = {0.8, 0.8, 1.0, 0.0};
    EXPECT_FALSE(bad.build(p0, rev, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_BLEND_REVERSAL");
  }
}

// ---------------------------------------------------------------------------
// 2. Previously Uncovered Geometry Classes: C3CartesianSpline,
//    RestrictedCartesianPath (Single & Nested) & C3JointSpline
// ---------------------------------------------------------------------------
TEST_F(GeometryToppCollocationFixture, C3SplinesAndRestrictedCartesianPathCoverage)
{
  // A) C3CartesianSpline: FD derivatives, C^3 knot continuity, coincident collapse, near-180° rejection.
  const std::vector<Eigen::Matrix4d> poses = {
    make_pose(0.22, -0.12, 0.22, M_PI, 0.0, 0.0),
    make_pose(0.26, -0.04, 0.26, M_PI, 0.10, 0.15),
    make_pose(0.30,  0.05, 0.24, M_PI, -0.08, 0.30),
    make_pose(0.25,  0.14, 0.28, M_PI, 0.05, -0.10),
    make_pose(0.22,  0.02, 0.23, M_PI, 0.0, 0.0),
  };
  std::vector<SourceLocation> locs;
  for (size_t i = 0; i + 1 < poses.size(); ++i) {
    locs.push_back({static_cast<int>(i + 1), 1, static_cast<int>(i), "sp"});
  }
  auto spline = std::make_shared<C3CartesianSpline>();
  std::string err;
  ASSERT_TRUE(spline->build(poses, locs, MotionOptions{0.8, 0.8, 1.0, 0.0}, err)) << err;
  EXPECT_GT(spline->total_length(), 0.2);
  verify_cartesian_path_fd(*spline, 50);

  // C^3 continuity across interior spline knots (p, R, p_s, p_ss, p_sss, w_s, w_ss).
  for (double b : spline->piece_boundaries()) {
    const CartesianSample sl = spline->eval_normalized(b - 1e-7);
    const CartesianSample sr = spline->eval_normalized(b + 1e-7);
    EXPECT_LT((sl.pose.topRightCorner<3, 1>() - sr.pose.topRightCorner<3, 1>()).norm(), 1e-6);
    EXPECT_LT((sl.p_s - sr.p_s).norm(), 1e-4);
    EXPECT_LT((sl.p_ss - sr.p_ss).norm(), 1e-3);
    EXPECT_LT((sl.p_sss - sr.p_sss).norm(), 5e-2);
    EXPECT_LT((sl.w_s - sr.w_s).norm(), 1e-4);
    EXPECT_LT((sl.w_ss - sr.w_ss).norm(), 1e-3);
  }

  // Near-180-degree orientation step rejected cleanly.
  {
    C3CartesianSpline bad_sp;
    const std::vector<Eigen::Matrix4d> flip = {
      make_pose(0.24, 0.0, 0.25, 0.0, 0.0, 0.0),
      make_pose(0.26, 0.0, 0.25, 0.0, 0.0, M_PI - 1e-4),
    };
    EXPECT_FALSE(bad_sp.build(flip, {locs[0], locs[1]}, MotionOptions{}, err));
  }

  // B) RestrictedCartesianPath (direct & nested) exact scaling and piece_boundaries mapping.
  {
    const double u1 = 0.25;
    const double span1 = 1.0 - u1;
    auto r1 = std::make_shared<RestrictedCartesianPath>(spline, u1);
    EXPECT_NEAR(r1->total_length(), span1 * spline->total_length(), 1e-9);
    verify_cartesian_path_fd(*r1, 30);

    const double u2 = 0.40;
    const double total_span = span1 * (1.0 - u2);
    RestrictedCartesianPath r2(r1, u2);
    EXPECT_NEAR(r2.total_length(), total_span * spline->total_length(), 1e-9);
    for (int k = 1; k < 10; ++k) {
      const double v = static_cast<double>(k) / 10.0;
      const double u_orig = u1 + span1 * (u2 + (1.0 - u2) * v);
      const CartesianSample s_orig = spline->eval_normalized(u_orig);
      const CartesianSample s_nest = r2.eval_normalized(v);
      EXPECT_LT((s_orig.pose.topRightCorner<3, 1>() - s_nest.pose.topRightCorner<3, 1>()).norm(), 1e-8);
      EXPECT_LT((s_nest.p_s - total_span * s_orig.p_s).norm(), 1e-6);
      EXPECT_LT((s_nest.p_ss - total_span * total_span * s_orig.p_ss).norm(), 1e-5);
      EXPECT_LT((s_nest.w_s - total_span * s_orig.w_s).norm(), 1e-6);
    }
  }

  // C) C3JointSpline: chord_length_parameters, build(), build_hermite(), pinned boundaries & FD.
  {
    const std::vector<std::array<double, 6>> knots = {
      {0.0, 0.2, 0.8, 0.0, 0.5, 0.0},
      {0.4, 0.1, 1.2, 0.3, 0.3, -0.4},
      {0.9, 0.4, 1.5, -0.2, 0.7, 0.2},
      {0.5, 0.3, 1.1, -0.4, 0.4, 0.6},
    };
    const auto u_chord = C3JointSpline::chord_length_parameters(knots);
    ASSERT_EQ(u_chord.size(), knots.size());
    EXPECT_DOUBLE_EQ(u_chord.front(), 0.0);
    EXPECT_DOUBLE_EQ(u_chord.back(), 1.0);
    for (size_t i = 1; i < u_chord.size(); ++i) {
      EXPECT_GT(u_chord[i], u_chord[i - 1]);
    }
    // Identical knots -> uniform fallback.
    const auto u_degen = C3JointSpline::chord_length_parameters({knots[0], knots[0], knots[0]});
    ASSERT_EQ(u_degen.size(), 3u);
    EXPECT_NEAR(u_degen[1], 0.5, 1e-9);

    C3JointSpline jsp;
    jsp.build(knots);
    jsp.set_pinned_boundaries({u_chord[1], u_chord[2]});
    ASSERT_EQ(jsp.piece_boundaries().size(), 2u);
    // Exact knot interpolation & central FD derivatives.
    for (size_t i = 0; i < knots.size(); ++i) {
      Vec6 q, qu, quu, quuu;
      jsp.eval(u_chord[i], q, qu, quu, quuu);
      for (int j = 0; j < 6; ++j) {
        EXPECT_NEAR(q[j], knots[i][static_cast<size_t>(j)], 1e-9);
      }
    }
    const double du = 1e-5;
    for (int i = 1; i < 40; ++i) {
      const double u = static_cast<double>(i) / 40.0;
      Vec6 qm, qum, quum, quuum, q0, qu0, quu0, quuu0, qp, qup, quup, quuup;
      jsp.eval(u - du, qm, qum, quum, quuum);
      jsp.eval(u, q0, qu0, quu0, quuu0);
      jsp.eval(u + du, qp, qup, quup, quuup);
      EXPECT_LT(((qp - qm) / (2.0 * du) - qu0).norm(), 1e-5);
      EXPECT_LT(((qup - qum) / (2.0 * du) - quu0).norm(), 1e-4);
      EXPECT_LT(((quup - quum) / (2.0 * du) - quuu0).norm(), 5e-3);
    }

    // build_hermite exact nodal (q, m1, m2, m3) matching.
    std::vector<Vec6> vk(3), m1(3), m2(3), m3(3);
    for (int k = 0; k < 3; ++k) {
      vk[static_cast<size_t>(k)] = Vec6::Constant(0.2 * k);
      m1[static_cast<size_t>(k)] = Vec6::Constant(0.5 - 0.1 * k);
      m2[static_cast<size_t>(k)] = Vec6::Constant(-0.3 + 0.2 * k);
      m3[static_cast<size_t>(k)] = Vec6::Constant(0.1 * (k + 1));
    }
    const std::vector<double> uh = {0.0, 0.45, 1.0};
    C3JointSpline hsp;
    hsp.build_hermite(vk, m1, m2, m3, uh);
    for (size_t k = 0; k < 3; ++k) {
      Vec6 q, qu, quu, quuu;
      hsp.eval(uh[k], q, qu, quu, quuu);
      EXPECT_LT((q - vk[k]).norm(), 1e-9);
      EXPECT_LT((qu - m1[k]).norm(), 1e-7);
      EXPECT_LT((quu - m2[k]).norm(), 1e-6);
      EXPECT_LT((quuu - m3[k]).norm(), 1e-5);
    }
  }
}

// ---------------------------------------------------------------------------
// 3. JointCompositePath (Local Triangle Convex Hull, FD, Restricted) &
//    TOPPJerkSolver (Joint-Only, Cartesian-Constrained, Options & Cancel)
// ---------------------------------------------------------------------------
TEST_F(GeometryToppCollocationFixture, JointCompositePathAndToppJerkSolverModes)
{
  const std::vector<MotionOptions> opts = {
    MotionOptions{0.9, 0.85, 0.9, 0.0},
    MotionOptions{0.6, 0.70, 0.8, 0.0},
    MotionOptions{0.8, 0.80, 0.9, 0.0},
  };
  const std::vector<SourceLocation> locs = {{1, 1, 0, "J1"}, {2, 1, 1, "J2"}, {3, 1, 2, "J3"}};
  const std::vector<JointCompositePath::Corner> corners = {{0.25, 0.25}, {0.25, 0.25}};

  // A) Hairpin joint reversal (> 165 deg) rejected cleanly.
  {
    const std::vector<std::array<double, 6>> hairpin_wps = {
      {0.0, 0.35, 1.0, 0.0, 0.65, 0.0},
      {0.8, 0.10, 1.5, 0.5, 0.40, -0.6},
      {-0.5, 0.45, 1.2, -0.4, 0.80, 0.7},
      {0.1, 0.25, 1.1, 0.1, 0.55, 0.0}
    };
    JointCompositePath bad_jpath;
    std::string bad_err;
    EXPECT_FALSE(bad_jpath.build(hairpin_wps, opts, locs, corners, bad_err));
    EXPECT_NE(bad_err.find("reversal angle"), std::string::npos);
  }

  // B) Smooth non-hairpin joint-space polyline with varying per-segment options.
  const std::vector<std::array<double, 6>> wps = {
    {0.0, 0.35, 1.0, 0.0, 0.65, 0.0},
    {0.6, 0.15, 1.4, 0.3, 0.45, -0.3},
    {0.9, 0.45, 1.8, -0.2, 0.85, 0.4},
    {0.2, 0.55, 1.3, -0.5, 0.50, 0.8}
  };

  JointCompositePath jpath;
  std::string err;
  std::vector<double> trims;
  ASSERT_TRUE(jpath.build(wps, opts, locs, corners, err, &trims)) << err;
  ASSERT_FALSE(jpath.empty());
  ASSERT_EQ(trims.size(), 2u);
  EXPECT_GT(trims[0], 0.0);
  EXPECT_GT(trims[1], 0.0);

  // Verify options_at() reflects varying per-segment scales.
  MotionOptions opt0, opt_mid;
  SourceLocation loc_tmp;
  ASSERT_TRUE(jpath.options_at(0.05, opt0, loc_tmp));
  ASSERT_TRUE(jpath.options_at(0.50, opt_mid, loc_tmp));
  EXPECT_NEAR(opt0.vel_scale, 0.9, 1e-9);
  EXPECT_NEAR(opt_mid.vel_scale, 0.6, 1e-9);

  // Local corner triangle convex-hull check on every blend piece:
  // Any point on corner k lies in conv(A_k, W_k, B_k) with barycentric weights >= 0, sum == 1.
  const auto jbounds = jpath.piece_boundaries();
  ASSERT_GE(jbounds.size(), 4u);  // seg0 | blend0 | seg1 | blend1 | seg2
  for (size_t c = 0; c < 2; ++c) {
    const double u_lo = jbounds[2 * c];
    const double u_hi = jbounds[2 * c + 1];
    Vec6 A, B, tmp1, tmp2, tmp3;
    jpath.eval(u_lo, A, tmp1, tmp2, tmp3);
    jpath.eval(u_hi, B, tmp1, tmp2, tmp3);
    Vec6 W;
    for (int j = 0; j < 6; ++j) {
      W[j] = wps[c + 1][static_cast<size_t>(j)];
    }
    Eigen::Matrix<double, 6, 2> E;
    E.col(0) = A - W;
    E.col(1) = B - W;
    for (int m = 1; m < 10; ++m) {
      const double u = u_lo + (u_hi - u_lo) * (static_cast<double>(m) / 10.0);
      Vec6 q;
      jpath.eval(u, q, tmp1, tmp2, tmp3);
      const Eigen::Vector2d ab = E.colPivHouseholderQr().solve(q - W);
      const double w_coeff = 1.0 - ab[0] - ab[1];
      EXPECT_LT((W + E * ab - q).norm(), 1e-6) << "corner " << c << " sample " << m;
      EXPECT_GE(ab[0], -1e-6);
      EXPECT_GE(ab[1], -1e-6);
      EXPECT_GE(w_coeff, -1e-6);
    }
  }

  // Central FD derivatives & restricted() chain-rule verification on JointCompositePath.
  {
    const double du = 1e-5;
    for (int i = 1; i < 40; ++i) {
      const double u = static_cast<double>(i) / 40.0;
      bool near_seam = false;
      for (double b : jbounds) {
        if (std::abs(u - b) < 2e-4) {
          near_seam = true;
        }
      }
      if (near_seam) {
        continue;
      }
      Vec6 qm, qum, quum, quuum, q0, qu0, quu0, quuu0, qp, qup, quup, quuup;
      jpath.eval(u - du, qm, qum, quum, quuum);
      jpath.eval(u, q0, qu0, quu0, quuu0);
      jpath.eval(u + du, qp, qup, quup, quuup);
      EXPECT_LT(((qp - qm) / (2.0 * du) - qu0).norm(), 2e-4);
      EXPECT_LT(((qup - qum) / (2.0 * du) - quu0).norm(), 5e-3);
      EXPECT_LT(((quup - quum) / (2.0 * du) - quuu0).norm(), 2e-1);
    }

    const double u_start = 0.33;
    const double span = 1.0 - u_start;
    const JointCompositePath sub = jpath.restricted(u_start);
    EXPECT_NEAR(sub.total_length(), span * jpath.total_length(), 1e-9);
    for (int k = 1; k < 10; ++k) {
      const double v = static_cast<double>(k) / 10.0;
      Vec6 qp, qup, quup, quuup, qs, qus, quus, quuus;
      jpath.eval(u_start + span * v, qp, qup, quup, quuup);
      sub.eval(v, qs, qus, quus, quuus);
      EXPECT_LT((qp - qs).norm(), 1e-7);
      EXPECT_LT((qus - span * qup).norm(), 1e-5);
      EXPECT_LT((quus - span * span * quup).norm(), 1e-4);
    }
  }

  // C) TOPPJerkSolver: joint-only solve with strict per-u option & path-consistency audit.
  SampledTrajectory1kHz traj;
  std::vector<std::string> warnings;
  ASSERT_TRUE(TOPPJerkSolver::solve(
    jpath, nullptr, engine_.get_joint_limits(), engine_.get_cartesian_limits(),
    0.9, 0.85, 0.9, locs.front(), traj, err, &warnings))
    << err;
  EXPECT_TRUE(warnings.empty()) << (warnings.empty() ? "" : warnings.front());
  ASSERT_GT(traj.samples.size(), 100u);

  const auto & limits = engine_.get_joint_limits();
  for (size_t k = 0; k < traj.samples.size(); ++k) {
    const auto & s = traj.samples[k];
    if (k > 0) {
      EXPECT_NEAR(s.time_sec - traj.samples[k - 1].time_sec, 0.001, 1e-6);
      EXPECT_GE(s.path_u, traj.samples[k - 1].path_u - 1e-9);
    }
    // Check path fidelity: s.q matches jpath.eval(s.path_u).
    Vec6 q_eval, qu_tmp, quu_tmp, quuu_tmp;
    jpath.eval(s.path_u, q_eval, qu_tmp, quu_tmp, quuu_tmp);
    MotionOptions local_opt;
    SourceLocation local_loc;
    ASSERT_TRUE(jpath.options_at(s.path_u, local_opt, local_loc));
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_NEAR(s.q[j], q_eval[static_cast<int>(j)], 1e-5);
      EXPECT_GE(s.q[j], limits[j].min_pos - 1e-5);
      EXPECT_LE(s.q[j], limits[j].max_pos + 1e-5);
      EXPECT_LE(std::abs(s.dq[j]), limits[j].max_vel * local_opt.vel_scale + 1e-3);
      EXPECT_LE(std::abs(s.ddq[j]), limits[j].max_acc * local_opt.acc_scale + 2e-2);
      if (k > 0) {
        const double jerk = std::abs(s.ddq[j] - traj.samples[k - 1].ddq[j]) / 0.001;
        EXPECT_LE(jerk, limits[j].max_jerk * local_opt.jerk_scale * 1.005 + 0.5);
      }
    }
  }
  // Check interior samples adjacent to start/end approach rest smoothly (not only hardcoded 0/last).
  for (size_t j = 0; j < 6; ++j) {
    EXPECT_NEAR(traj.samples.front().dq[j], 0.0, 1e-7);
    EXPECT_NEAR(traj.samples.back().dq[j], 0.0, 1e-7);
    EXPECT_NEAR(traj.samples.back().ddq[j], 0.0, 1e-6);
    EXPECT_LT(std::abs(traj.samples[1].dq[j]), 0.05);
    EXPECT_LT(std::abs(traj.samples[traj.samples.size() - 2].dq[j]), 0.05);
  }

  // D) Cartesian-constrained TOPPJerkSolver (cart_path != nullptr): verify Cartesian vel/acc limits!
  {
    const Eigen::Matrix4d p0 = make_pose(0.24, -0.10, 0.25, M_PI, 0.0, 0.0);
    MotionStatement ml;
    ml.loc = {1, 1, 0, "CartTopp"};
    ml.type = MotionCommandType::MOVE_L;
    ml.pose_target = make_pose(0.24, 0.12, 0.25, M_PI, 0.0, 0.3);
    ml.options = {0.7, 0.7, 0.9, 0.0};
    CompositeCartesianPath cpath;
    SourceLocation el;
    std::string ec, em;
    ASSERT_TRUE(cpath.build(p0, {ml}, el, ec, em)) << ec << ": " << em;

    // Sample IK knots along the Cartesian path to construct C3JointSpline.
    const int n_ik = 25;
    std::vector<std::array<double, 6>> ik_knots;
    std::vector<double> u_knots;
    std::array<double, 6> q_prev{0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
    for (int i = 0; i <= n_ik; ++i) {
      const double u = static_cast<double>(i) / n_ik;
      const auto cs = cpath.eval_normalized(u);
      std::vector<std::array<double, 6>> sols;
      ASSERT_EQ(
        engine_.solve_optimal_ik(cs.pose, q_prev, sols, i > 0),
        lite6_kinematics::IKResult::SUCCESS);
      q_prev = sols.front();
      ik_knots.push_back(q_prev);
      u_knots.push_back(u);
    }
    C3JointSpline jspline;
    jspline.build(ik_knots, u_knots);

    SampledTrajectory1kHz ctraj;
    warnings.clear();
    ASSERT_TRUE(TOPPJerkSolver::solve(
      jspline, &cpath, engine_.get_joint_limits(), engine_.get_cartesian_limits(),
      0.7, 0.7, 0.9, ml.loc, ctraj, err, &warnings))
      << err;
    ASSERT_GT(ctraj.samples.size(), 50u);

    const auto & clim = engine_.get_cartesian_limits();
    Eigen::Vector3d previous_linear = Eigen::Vector3d::Zero(), previous_angular = Eigen::Vector3d::Zero();
    for (size_t k = 1; k < ctraj.samples.size(); ++k) {
      const Eigen::Matrix4d T0 = engine_.forward_pose(ctraj.samples[k - 1].q);
      const Eigen::Matrix4d T1 = engine_.forward_pose(ctraj.samples[k].q);
      const double v_lin = (T1.topRightCorner<3, 1>() - T0.topRightCorner<3, 1>()).norm() / 0.001;
      const double v_ang =
        pinocchio::log3(T1.topLeftCorner<3, 3>() * T0.topLeftCorner<3, 3>().transpose()).norm() / 0.001;
      EXPECT_LE(v_lin, clim.max_trans_vel * 0.7 + 0.02);
      EXPECT_LE(v_ang, clim.max_rot_vel * 0.7 + 0.05);
      const Eigen::Vector3d linear = (T1.topRightCorner<3, 1>() - T0.topRightCorner<3, 1>()) / 0.001;
      const Eigen::Vector3d angular = pinocchio::log3(T1.topLeftCorner<3, 3>() * T0.topLeftCorner<3, 3>().transpose()) / 0.001;
      if (k > 1) {
        EXPECT_LE(((linear - previous_linear) / 0.001).norm(), clim.max_trans_acc * 0.7 + 0.03);
        EXPECT_LE(((angular - previous_angular) / 0.001).norm(), clim.max_rot_acc * 0.7 + 0.05);
      }
      previous_linear = linear; previous_angular = angular;
    }
  }

  // E) TOPPSolveOptions: cancellation & max_ipm_iters_override handling.
  {
    SampledTrajectory1kHz cancel_traj;
    TOPPSolveOptions cancel_opts;
    cancel_opts.is_cancelled = []() { return true; };
    EXPECT_FALSE(TOPPJerkSolver::solve(
      jpath, nullptr, engine_.get_joint_limits(), engine_.get_cartesian_limits(),
      0.9, 0.85, 0.9, locs.front(), cancel_traj, err, nullptr, cancel_opts));

    SampledTrajectory1kHz low_iter_traj;
    std::vector<std::string> low_iter_warnings;
    TOPPSolveOptions low_opts;
    low_opts.max_ipm_iters_override = 1;
    const bool ok = TOPPJerkSolver::solve(
      jpath, nullptr, engine_.get_joint_limits(), engine_.get_cartesian_limits(),
      0.9, 0.85, 0.9, locs.front(), low_iter_traj, err, &low_iter_warnings, low_opts);
    // With only 1 IPM iteration it must either report a warning on fallback or fail cleanly.
    EXPECT_TRUE(!ok || !low_iter_warnings.empty());
  }
}

// ---------------------------------------------------------------------------
// 4. Analytical Pinocchio TCP Derivative Verification vs Central Finite Diffs
//    (Tightened Tolerances, Flag Parity, Jacobian Identity & Near-Singular Wrist)
// ---------------------------------------------------------------------------
TEST_F(GeometryToppCollocationFixture, AnalyticalTcpDerivativesMatchFiniteDifferences)
{
  const auto & model = engine_.get_pin_model();
  auto data = engine_.create_data_workspace();
  const auto tcp_id = engine_.tcp_frame_id();

  std::mt19937_64 rng(991122ULL);
  for (int trial = 0; trial < 24; ++trial) {
    Vec6 q, dq, ddq;
    q << std::uniform_real_distribution<double>(-1.5, 1.5)(rng),
         std::uniform_real_distribution<double>(-0.5, 0.6)(rng),
         std::uniform_real_distribution<double>(0.6, 2.0)(rng),
         std::uniform_real_distribution<double>(-1.5, 1.5)(rng),
         (trial >= 20)
           ? std::uniform_real_distribution<double>(0.05, 0.10)(rng)  // near-singular wrist
           : std::uniform_real_distribution<double>(0.3, 1.2)(rng),
         std::uniform_real_distribution<double>(-1.5, 1.5)(rng);
    for (int i = 0; i < 6; ++i) {
      dq[i] = std::uniform_real_distribution<double>(-1.5, 1.5)(rng);
      ddq[i] = std::uniform_real_distribution<double>(-4.0, 4.0)(rng);
    }

    CartesianCollocationSolver::TcpDerivatives ana, no_deriv;
    CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, q, dq, ddq, true, ana);
    CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, q, dq, ddq, false, no_deriv);

    // compute_derivatives=true vs false must agree identically on kinematic outputs.
    EXPECT_LT((ana.p - no_deriv.p).norm(), 1e-12);
    EXPECT_LT((ana.R - no_deriv.R).norm(), 1e-12);
    EXPECT_LT((ana.v_lin - no_deriv.v_lin).norm(), 1e-12);
    EXPECT_LT((ana.v_ang - no_deriv.v_ang).norm(), 1e-12);
    EXPECT_LT((ana.a_lin - no_deriv.a_lin).norm(), 1e-12);
    EXPECT_LT((ana.a_ang - no_deriv.a_ang).norm(), 1e-12);
    EXPECT_NEAR(ana.sigma_smooth, no_deriv.sigma_smooth, 1e-12);

    // Exact Jacobian twist identity: J_lwa * dq == [v_lin; v_ang].
    const Vec6 twist = ana.J_lwa * dq;
    EXPECT_LT((twist.head<3>() - ana.v_lin).norm(), 1e-12);
    EXPECT_LT((twist.tail<3>() - ana.v_ang).norm(), 1e-12);

    // Smooth singular value lower-bounds the true minimum singular value of characteristic-length-scaled J.
    Eigen::Matrix<double, 6, 6> Jn = ana.J_lwa;
    Jn.topRows<3>() /= 0.25;
    Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(Jn);
    const double sigma_min = svd.singularValues()[5];
    EXPECT_GT(ana.sigma_smooth, 0.0);
    EXPECT_LE(ana.sigma_smooth, sigma_min + 1e-6);

    const double eps = 1e-6;
    for (int j = 0; j < 6; ++j) {
      Vec6 qp = q, qm = q, dqp = dq, dqm = dq, ddqp = ddq, ddqm = ddq;
      qp[j] += eps; qm[j] -= eps;
      dqp[j] += eps; dqm[j] -= eps;
      ddqp[j] += eps; ddqm[j] -= eps;

      CartesianCollocationSolver::TcpDerivatives tp, tm;
      CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, qp, dq, ddq, false, tp);
      CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, qm, dq, ddq, false, tm);
      EXPECT_LT(((tp.v_lin - tm.v_lin) / (2 * eps) - ana.dv_lin_dq.col(j)).norm(), 5e-5);
      EXPECT_LT(((tp.v_ang - tm.v_ang) / (2 * eps) - ana.dv_ang_dq.col(j)).norm(), 5e-5);
      EXPECT_LT(((tp.a_lin - tm.a_lin) / (2 * eps) - ana.da_lin_dq.col(j)).norm(), 2e-4);
      EXPECT_LT(((tp.a_ang - tm.a_ang) / (2 * eps) - ana.da_ang_dq.col(j)).norm(), 2e-4);
      EXPECT_NEAR((tp.sigma_smooth - tm.sigma_smooth) / (2 * eps), ana.dsigma_dq[j], 2e-4);

      CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, q, dqp, ddq, false, tp);
      CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, q, dqm, ddq, false, tm);
      EXPECT_LT(((tp.a_lin - tm.a_lin) / (2 * eps) - ana.da_lin_dv.col(j)).norm(), 5e-5);
      EXPECT_LT(((tp.a_ang - tm.a_ang) / (2 * eps) - ana.da_ang_dv.col(j)).norm(), 5e-5);

      CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, q, dq, ddqp, false, tp);
      CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, q, dq, ddqm, false, tm);
      EXPECT_LT(((tp.a_lin - tm.a_lin) / (2 * eps) - ana.da_lin_da.col(j)).norm(), 5e-5);
      EXPECT_LT(((tp.a_ang - tm.a_ang) / (2 * eps) - ana.da_ang_da.col(j)).norm(), 5e-5);
    }
  }
}

// ---------------------------------------------------------------------------
// 5. CartesianCollocationSolver: Full Multi-Waypoint PVA Audit, Collocation
//    CartesianPath, Explicit dt, Cancellation & Diagnostic Error Coverage
// ---------------------------------------------------------------------------
TEST_F(GeometryToppCollocationFixture, CartesianCollocationFullAuditExplicitDtCancelAndErrors)
{
  const std::array<double, 6> start_q{0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
  std::vector<CartesianCollocationWaypoint> wps(3);

  wps[0].loc = {10, 1, 0, "cp0"};
  wps[0].pose = make_pose(0.24, 0.14, 0.30, M_PI, 0.05, 0.2);
  wps[0].velocity = std::array<double, 6>{0.05, 0.08, 0.02, 0.0, 0.0, 0.1};
  wps[0].acceleration = std::array<double, 6>{0.0, -0.05, 0.02, 0.0, 0.0, 0.0};

  wps[1].loc = {14, 1, 1, "cp1"};
  wps[1].pose = make_pose(0.26, -0.14, 0.26, M_PI, -0.05, -0.2);
  wps[1].velocity = std::array<double, 6>{-0.04, -0.06, -0.02, 0.0, 0.0, -0.1};

  wps[2].loc = {18, 1, 2, "cp2"};
  wps[2].pose = make_pose(0.25, 0.0, 0.22, M_PI, 0.0, 0.0);
  wps[2].velocity = std::array<double, 6>{0, 0, 0, 0, 0, 0};
  wps[2].acceleration = std::array<double, 6>{0, 0, 0, 0, 0, 0};

  CartesianCollocationResult res;
  std::vector<lite6_interfaces::msg::CompileDiagnostic> diags;
  ASSERT_TRUE(CartesianCollocationSolver::solve(
    engine_, start_q, wps, engine_.get_joint_limits(), engine_.get_cartesian_limits(),
    MotionOptions{0.9, 0.9, 1.0, 0.0}, res, diags))
    << (diags.empty() ? "unknown" : diags.front().message);

  EXPECT_TRUE(res.converged);
  EXPECT_TRUE(res.kkt_optimal);
  EXPECT_TRUE(diags.empty());
  ASSERT_EQ(res.segment_durations.size(), 3u);
  ASSERT_GT(res.trajectory.samples.size(), 100u);
  ASSERT_NE(res.cartesian_path, nullptr);
  EXPECT_GT(res.cartesian_path->total_length(), 0.2);

  // Audit ALL intermediate & final waypoints (pose, orientation, pinned twist & accel).
  const auto & model = engine_.get_pin_model();
  auto data = engine_.create_data_workspace();
  const auto tcp_id = engine_.tcp_frame_id();
  double t_cum = 0.0;
  for (size_t wi = 0; wi < wps.size(); ++wi) {
    t_cum += res.segment_durations[wi];
    const size_t idx = std::min(
      res.trajectory.samples.size() - 1,
      static_cast<size_t>(std::llround(t_cum * 1000.0)));
    const auto & s = res.trajectory.samples[idx];
    Vec6 qv, dqv, ddqv;
    for (int j = 0; j < 6; ++j) {
      qv[j] = s.q[static_cast<size_t>(j)];
      dqv[j] = s.dq[static_cast<size_t>(j)];
      ddqv[j] = s.ddq[static_cast<size_t>(j)];
    }
    CartesianCollocationSolver::TcpDerivatives td;
    CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, qv, dqv, ddqv, false, td);

    EXPECT_LT((td.p - wps[wi].pose.topRightCorner<3, 1>()).norm(), 2e-3) << "wp " << wi;
    const double rot_err =
      pinocchio::log3(td.R * wps[wi].pose.topLeftCorner<3, 3>().transpose()).norm();
    EXPECT_LT(rot_err, 5e-3) << "wp " << wi;
    if (wps[wi].velocity) {
      const Eigen::Map<const Vec6> v_ref(wps[wi].velocity->data());
      EXPECT_LT((td.v_lin - v_ref.head<3>()).norm(), 2e-2) << "wp " << wi;
      EXPECT_LT((td.v_ang - v_ref.tail<3>()).norm(), 3e-2) << "wp " << wi;
    }
    if (wps[wi].acceleration) {
      const Eigen::Map<const Vec6> a_ref(wps[wi].acceleration->data());
      EXPECT_LT((td.a_lin - a_ref.head<3>()).norm(), 5e-2) << "wp " << wi;
      EXPECT_LT((td.a_ang - a_ref.tail<3>()).norm(), 8e-2) << "wp " << wi;
    }
  }

  // Dense audit: 1 ms grid, joint & Cartesian limits, FD consistency, collision-freedom, rest endpoints.
  const auto & jlim = engine_.get_joint_limits();
  const auto & clim = engine_.get_cartesian_limits();
  auto ws = engine_.collision_workspace();
  for (size_t k = 0; k < res.trajectory.samples.size(); ++k) {
    const auto & s = res.trajectory.samples[k];
    if (k > 0) {
      EXPECT_NEAR(s.time_sec - res.trajectory.samples[k - 1].time_sec, 0.001, 1e-6);
    }
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_GE(s.q[j], jlim[j].min_pos - 1e-4);
      EXPECT_LE(s.q[j], jlim[j].max_pos + 1e-4);
      EXPECT_LE(std::abs(s.dq[j]), jlim[j].max_vel * 0.9 + 5e-3);
      EXPECT_LE(std::abs(s.ddq[j]), jlim[j].max_acc * 0.9 + 5e-2);
      if (k > 0) {
        const double jerk = std::abs(s.ddq[j] - res.trajectory.samples[k - 1].ddq[j]) / 0.001;
        EXPECT_LE(jerk, jlim[j].max_jerk + 3.0);
      }
    }
    {
      EXPECT_FALSE(engine_.check_collision(s.q, ws)) << "sample " << k;
      Vec6 qv, dqv, ddqv;
      for (int j = 0; j < 6; ++j) {
        qv[j] = s.q[static_cast<size_t>(j)];
        dqv[j] = s.dq[static_cast<size_t>(j)];
        ddqv[j] = s.ddq[static_cast<size_t>(j)];
      }
      CartesianCollocationSolver::TcpDerivatives td;
      CartesianCollocationSolver::evaluate_tcp_derivatives(model, data, tcp_id, qv, dqv, ddqv, false, td);
      EXPECT_LE(td.v_lin.norm(), clim.max_trans_vel * 0.9 + 2e-2);
      EXPECT_LE(td.v_ang.norm(), clim.max_rot_vel * 0.9 + 5e-2);
      EXPECT_LE(td.a_lin.norm(), clim.max_trans_acc * 0.9 + 5e-2);
      EXPECT_LE(td.a_ang.norm(), clim.max_rot_acc * 0.9 + 8e-2);
    }
  }
  for (size_t j = 0; j < 6; ++j) {
    EXPECT_NEAR(res.trajectory.samples.front().dq[j], 0.0, 1e-6);
    EXPECT_NEAR(res.trajectory.samples.back().dq[j], 0.0, 1e-6);
    EXPECT_NEAR(res.trajectory.samples.back().ddq[j], 0.0, 1e-5);
  }

  // Verify returned CollocationCartesianPath & RestrictedCartesianPath wrapper.
  // CollocationCartesianPath provides exact C^2 kinematics (p_s, p_ss, w_s, w_ss) and sets p_sss = 0.
  verify_cartesian_path_fd(*res.cartesian_path, 30, /*check_psss=*/false);
  RestrictedCartesianPath sub_colloc(res.cartesian_path, 0.4);
  EXPECT_NEAR(sub_colloc.total_length(), 0.6 * res.cartesian_path->total_length(), 1e-9);
  verify_cartesian_path_fd(sub_colloc, 20, /*check_psss=*/false);

  // Explicit dt test: pin segment 0 duration to 0.90 s.
  {
    auto dt_wps = wps;
    dt_wps.resize(2);
    dt_wps[0].dt = 0.90;
    dt_wps[1].velocity = std::array<double, 6>{0, 0, 0, 0, 0, 0};
    dt_wps[1].acceleration = std::array<double, 6>{0, 0, 0, 0, 0, 0};
    CartesianCollocationResult dt_res;
    diags.clear();
    ASSERT_TRUE(CartesianCollocationSolver::solve(
      engine_, start_q, dt_wps, jlim, clim, MotionOptions{0.9, 0.9, 1.0, 0.0}, dt_res, diags))
      << (diags.empty() ? "unknown" : diags.front().message);
    ASSERT_EQ(dt_res.segment_durations.size(), 2u);
    EXPECT_NEAR(dt_res.segment_durations[0], 0.90, 2e-3);
  }

  // Cooperative cancellation -> ERR_CANCELLED.
  {
    CartesianCollocationResult cancel_res;
    diags.clear();
    EXPECT_FALSE(CartesianCollocationSolver::solve(
      engine_, start_q, wps, jlim, clim, MotionOptions{0.9, 0.9, 1.0, 0.0},
      cancel_res, diags, []() { return true; }));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_CANCELLED");
  }

  // Input / kinematic error diagnostics:
  // 1) Acceleration without velocity on an interior waypoint (k + 1 < M) -> ERR_PVA_ACC_REQUIRES_VEL.
  {
    std::vector<CartesianCollocationWaypoint> bad_acc(2);
    bad_acc[0].loc = {1, 1, 0, "acc_only"};
    bad_acc[0].pose = wps[0].pose;
    bad_acc[0].acceleration = std::array<double, 6>{0.1, 0, 0, 0, 0, 0};
    bad_acc[1].loc = {2, 1, 1, "end"};
    bad_acc[1].pose = wps[2].pose;
    CartesianCollocationResult r;
    diags.clear();
    EXPECT_FALSE(CartesianCollocationSolver::solve(
      engine_, start_q, bad_acc, jlim, clim, MotionOptions{0.9, 0.9, 1.0, 0.0}, r, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_PVA_ACC_REQUIRES_VEL");
  }
  // 2) Cartesian velocity limit exceeded on an interior waypoint -> ERR_PVA_CART_VEL_LIMIT.
  {
    std::vector<CartesianCollocationWaypoint> bad_vel(2);
    bad_vel[0].loc = {2, 1, 0, "fast_vel"};
    bad_vel[0].pose = wps[0].pose;
    bad_vel[0].velocity = std::array<double, 6>{5.0, 0, 0, 0, 0, 0};
    bad_vel[1].loc = {3, 1, 1, "end"};
    bad_vel[1].pose = wps[2].pose;
    CartesianCollocationResult r;
    diags.clear();
    EXPECT_FALSE(CartesianCollocationSolver::solve(
      engine_, start_q, bad_vel, jlim, clim, MotionOptions{0.9, 0.9, 1.0, 0.0}, r, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_PVA_CART_VEL_LIMIT");
  }
  // 3) Unreachable pose -> ERR_NO_IK_SOLUTION.
  {
    std::vector<CartesianCollocationWaypoint> unreach(1);
    unreach[0].loc = {3, 1, 0, "far"};
    unreach[0].pose = make_pose(3.0, 0.0, 0.5, M_PI, 0.0, 0.0);
    CartesianCollocationResult r;
    diags.clear();
    EXPECT_FALSE(CartesianCollocationSolver::solve(
      engine_, start_q, unreach, jlim, clim, MotionOptions{0.9, 0.9, 1.0, 0.0}, r, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_NO_IK_SOLUTION");
  }
  // 4) Waypoint cap (> 64) -> ERR_PVA_WAYPOINT_LIMIT.
  {
    std::vector<CartesianCollocationWaypoint> too_many(65, wps[2]);
    CartesianCollocationResult r;
    diags.clear();
    EXPECT_FALSE(CartesianCollocationSolver::solve(
      engine_, start_q, too_many, jlim, clim, MotionOptions{0.9, 0.9, 1.0, 0.0}, r, diags));
    ASSERT_FALSE(diags.empty());
    EXPECT_EQ(diags.front().code, "ERR_PVA_WAYPOINT_LIMIT");
  }
}

}  // namespace

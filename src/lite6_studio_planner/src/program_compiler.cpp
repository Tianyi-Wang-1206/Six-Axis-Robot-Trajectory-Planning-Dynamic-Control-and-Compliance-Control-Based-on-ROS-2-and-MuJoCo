#include "lite6_studio_planner/program_compiler.hpp"
#include "lite6_kinematics/motion_tolerances.hpp"
#include "lite6_interfaces/compliance_validation.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <rclcpp/duration.hpp>
#include <Eigen/SVD>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace lite6_studio_planner
{
namespace
{

using D = lite6_interfaces::msg::CompileDiagnostic;
using IKResult = lite6_kinematics::IKResult;

constexpr double kCharLength = 0.25;  // m/rad; matches KinematicsEngine & curve_geometry

const std::vector<std::string> kJointNames = {
  "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

builtin_interfaces::msg::Duration make_ros_duration(double t_sec)
{
  const int64_t total_ns = static_cast<int64_t>(std::llround(t_sec * 1e9));
  builtin_interfaces::msg::Duration d;
  d.sec = static_cast<int32_t>(total_ns / 1000000000LL);
  d.nanosec = static_cast<uint32_t>(total_ns % 1000000000LL);
  return d;
}

double rot_diff(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  return std::abs(Eigen::AngleAxisd(a.transpose() * b).angle());
}

void add_diag_with_severity(
  std::vector<D> & diags,
  uint8_t severity,
  uint8_t stage,
  const SourceLocation & loc,
  const std::string & code,
  const std::string & msg)
{
  // Keep space for at least one fatal error even after many warnings, while strictly
  // capping growth so enforce_diagnostic_budget() can emit a truncation notice.
  if (severity == D::SEVERITY_ERROR) {
    if (diags.size() >= DSLParser::kMaxDiagnostics - 1) {
      for (auto it = diags.rbegin(); it != diags.rend(); ++it) {
        if (it->severity != D::SEVERITY_ERROR) {
          diags.erase(std::next(it).base());
          break;
        }
      }
      if (diags.size() >= DSLParser::kMaxDiagnostics) {
        return;
      }
    }
  } else if (diags.size() >= DSLParser::kMaxDiagnostics) {
    return;
  }
  D d;
  d.severity = severity;
  d.stage = stage;
  d.line_number = loc.line;
  d.column_number = loc.column;
  d.statement_index = loc.statement_index;
  d.command_text = DSLParser::sanitize_bounded_text(loc.text, DSLParser::kMaxSnippetChars);
  d.code = DSLParser::sanitize_bounded_text(code, 64);
  d.message = DSLParser::sanitize_bounded_text(msg, DSLParser::kMaxDiagnosticMessageChars);
  diags.push_back(std::move(d));
}

void add_diag(
  std::vector<D> & diags,
  uint8_t stage,
  const SourceLocation & loc,
  const std::string & code,
  const std::string & msg)
{
  add_diag_with_severity(diags, D::SEVERITY_ERROR, stage, loc, code, msg);
}

void add_warning(
  std::vector<D> & diags,
  uint8_t stage,
  const SourceLocation & loc,
  const std::string & code,
  const std::string & msg)
{
  add_diag_with_severity(diags, D::SEVERITY_WARNING, stage, loc, code, msg);
}

std::string first_error_message(const std::vector<D> & diags, const std::string & fallback)
{
  for (const auto & d : diags) {
    if (d.severity == D::SEVERITY_ERROR) {
      return d.message;
    }
  }
  return diags.empty() ? fallback : diags.front().message;
}

std::string ik_error_code(IKResult res)
{
  switch (res) {
    case IKResult::ERR_SINGULARITY: return "ERR_SINGULARITY";
    case IKResult::ERR_QUADRANT_JUMP: return "ERR_QUADRANT_JUMP";
    case IKResult::ERR_LIMIT_OR_COLLISION: return "ERR_IK_LIMIT_OR_COLLISION";
    default: return "ERR_NO_IK_SOLUTION";
  }
}

void populate_execution_block(
  const SampledTrajectory1kHz & sampled,
  bool is_impedance,
  const ImpedanceParams & imp_params,
  ExecutionBlock & blk)
{
  blk.type = is_impedance ?
    ExecutionBlockType::IMPEDANCE_TRAJECTORY :
    ExecutionBlockType::RIGID_TRAJECTORY;
  blk.loc = sampled.samples.front().loc;
  blk.start_joints = sampled.samples.front().q;
  blk.end_joints = sampled.samples.back().q;
  blk.duration_sec = sampled.duration_sec;
  blk.sample_locations.clear();
  blk.sample_locations.reserve(sampled.samples.size());
  blk.sample_path_u.clear();
  blk.sample_path_u.reserve(sampled.samples.size());
  for (const auto & smp : sampled.samples) {
    blk.sample_path_u.push_back(smp.path_u);
  }

  if (is_impedance) {
    blk.impedance_params = imp_params;
    blk.impedance_goal.joint_names = kJointNames;
    blk.impedance_goal.transition_time = imp_params.transition_time;
    blk.impedance_goal.end_behavior = imp_params.end_behavior;
    blk.impedance_goal.points.clear();
    blk.impedance_goal.points.reserve(sampled.samples.size());
    for (const auto & s : sampled.samples) {
      lite6_interfaces::msg::ImpedanceTrajectoryPoint pt;
      pt.time_from_start = make_ros_duration(s.time_sec);
      pt.positions = s.q;
      pt.velocities = s.dq;
      pt.accelerations = s.ddq;
      pt.translation_stiffness = imp_params.kt;
      pt.translation_damping = imp_params.dt;
      pt.rotation_stiffness = imp_params.kr;
      pt.rotation_damping = imp_params.dr;
      pt.nullspace_damping = imp_params.null_damping;
      pt.wrench_ff = imp_params.wrench_ff;
      blk.impedance_goal.points.push_back(pt);
      blk.sample_locations.push_back(s.loc);
    }
  } else {
    blk.rigid_trajectory.joint_names = kJointNames;
    blk.rigid_trajectory.points.clear();
    blk.rigid_trajectory.points.reserve(sampled.samples.size());
    for (const auto & s : sampled.samples) {
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.time_from_start = make_ros_duration(s.time_sec);
      pt.positions.assign(s.q.begin(), s.q.end());
      pt.velocities.assign(s.dq.begin(), s.dq.end());
      pt.accelerations.assign(s.ddq.begin(), s.ddq.end());
      blk.rigid_trajectory.points.push_back(pt);
      blk.sample_locations.push_back(s.loc);
    }
  }
}

using Mat6 = Eigen::Matrix<double, 6, 6>;

Vec6 to_vec6(const std::array<double, 6> & a)
{
  Vec6 v;
  for (int i = 0; i < 6; ++i) {
    v[i] = a[static_cast<size_t>(i)];
  }
  return v;
}

std::array<double, 6> to_array(const Vec6 & v)
{
  std::array<double, 6> a{};
  for (int i = 0; i < 6; ++i) {
    a[static_cast<size_t>(i)] = v[i];
  }
  return a;
}

// Twist derivatives [p; w] of a Cartesian sample with respect to the path parameter.
void cartesian_derivatives(const CartesianSample & cs, Vec6 & v1, Vec6 & v2)
{
  v1.head<3>() = cs.p_s;
  v1.tail<3>() = cs.w_s;
  v2.head<3>() = cs.p_ss;
  v2.tail<3>() = cs.w_ss;
}

// Differential kinematics on the LOCAL_WORLD_ALIGNED TCP Jacobian:
//   J q1 = V1,   J q2 = V2 - dJ(q, q1) q1.
bool differential_kinematics(
  const pinocchio::Model & model, pinocchio::Data & data, pinocchio::FrameIndex tcp,
  const Vec6 & q, const Vec6 & v1, const Vec6 & v2, Vec6 & q1, Vec6 & q2)
{
  pinocchio::Data::Matrix6x J(6, 6), dJ(6, 6);
  J.setZero();
  dJ.setZero();
  pinocchio::computeFrameJacobian(model, data, q, tcp, pinocchio::LOCAL_WORLD_ALIGNED, J);
  const Mat6 J6 = J;
  const Eigen::FullPivLU<Mat6> lu(J6);
  if (!lu.isInvertible()) {
    return false;
  }
  q1 = lu.solve(v1);
  pinocchio::computeJointJacobiansTimeVariation(model, data, q, q1);
  pinocchio::updateFramePlacement(model, data, tcp);
  pinocchio::getFrameJacobianTimeVariation(model, data, tcp, pinocchio::LOCAL_WORLD_ALIGNED, dJ);
  q2 = lu.solve(v2 - dJ * q1);
  return q1.allFinite() && q2.allFinite();
}

// Newton refinement of an IK solution onto the exact target pose (keeps the branch).
bool newton_ik(
  const pinocchio::Model & model, pinocchio::Data & data, pinocchio::FrameIndex tcp,
  const Eigen::Matrix4d & target, const Vec6 & q_guess, Vec6 & q_out)
{
  const Eigen::Vector3d p_t = target.topRightCorner<3, 1>();
  const Eigen::Matrix3d r_t = target.topLeftCorner<3, 3>();
  Vec6 q = q_guess;
  pinocchio::Data::Matrix6x J(6, 6);
  for (int it = 0; it < 8; ++it) {
    pinocchio::forwardKinematics(model, data, q);
    const auto & frame = pinocchio::updateFramePlacement(model, data, tcp);
    Vec6 e;
    e.head<3>() = p_t - frame.translation();
    e.tail<3>() = pinocchio::log3(Eigen::Matrix3d(r_t * frame.rotation().transpose()));
    if (e.norm() < 1e-13) {
      break;
    }
    J.setZero();
    pinocchio::computeFrameJacobian(model, data, q, tcp, pinocchio::LOCAL_WORLD_ALIGNED, J);
    q += Mat6(J).fullPivLu().solve(e);
    if (!q.allFinite()) {
      return false;
    }
  }
  pinocchio::forwardKinematics(model, data, q);
  const auto & frame = pinocchio::updateFramePlacement(model, data, tcp);
  const double p_err = (p_t - frame.translation()).norm();
  const double r_err = pinocchio::log3(Eigen::Matrix3d(r_t * frame.rotation().transpose())).norm();
  q_out = q;
  return p_err < 1e-9 && r_err < 1e-8 && (q - q_guess).cwiseAbs().maxCoeff() < 0.05;
}

// Samples a phase-synchronized S-curve; path_u maps the normalized progress s in [0, 1].
SampledTrajectory1kHz scurve_samples(
  const MultiAxisSCurve & scurve, const SourceLocation & loc,
  double path_u_start, double path_u_end,
  const ProgramCompiler::Cancellation & is_cancelled = {},
  bool * out_cancelled = nullptr)
{
  if (out_cancelled != nullptr) {
    *out_cancelled = false;
  }
  SampledTrajectory1kHz sampled;
  if (!std::isfinite(scurve.duration()) || scurve.duration() < 0.0 || scurve.duration() > 300.0) {
    return sampled;
  }
  const int total_ticks = std::max(1, static_cast<int>(std::llround(scurve.duration() * 1000.0)));
  sampled.duration_sec = static_cast<double>(total_ticks) * 0.001;
  sampled.samples.reserve(static_cast<size_t>(total_ticks + 1));
  for (int tick = 0; tick <= total_ticks; ++tick) {
    if (tick % 64 == 0 && is_cancelled && is_cancelled()) {
      if (out_cancelled != nullptr) {
        *out_cancelled = true;
      }
      sampled.samples.clear();
      sampled.duration_sec = 0.0;
      return sampled;
    }
    const double t = static_cast<double>(tick) * 0.001;
    SampledTrajectory1kHz::Sample smp;
    smp.time_sec = t;
    const double prog = (tick == total_ticks) ? 1.0 : scurve.progress(t);
    smp.path_u = path_u_start + prog * (path_u_end - path_u_start);
    std::array<double, 6> jrk{};
    scurve.eval(t, smp.q, smp.dq, smp.ddq, jrk);
    if (tick == 0 || tick == total_ticks) {
      smp.dq.fill(0.0);
      smp.ddq.fill(0.0);
    }
    smp.loc = loc;
    sampled.samples.push_back(smp);
  }
  return sampled;
}

// Appends b after a; both must meet at rest at the same configuration.
void append_at_rest(SampledTrajectory1kHz & a, const SampledTrajectory1kHz & b)
{
  if (a.samples.empty()) {
    a = b;
    return;
  }
  const double t0 = a.samples.back().time_sec;
  for (size_t k = 1; k < b.samples.size(); ++k) {
    auto smp = b.samples[k];
    smp.time_sec += t0;
    a.samples.push_back(smp);
  }
  a.duration_sec = a.samples.back().time_sec;
}

bool segment_collision_free(
  const lite6_kinematics::KinematicsEngine & engine,
  lite6_kinematics::KinematicsEngine::CollisionWorkspace & workspace,
  const std::array<double, 6> & q0,
  const std::array<double, 6> & q1)
{
  double max_step = 0.0;
  for (size_t i = 0; i < 6; ++i) {
    max_step = std::max(max_step, std::abs(q1[i] - q0[i]));
  }
  const int subdivs = std::max(1, static_cast<int>(std::ceil(max_step / 0.04)));
  for (int sub = 1; sub <= subdivs; ++sub) {
    const double alpha = static_cast<double>(sub) / static_cast<double>(subdivs);
    std::array<double, 6> q_interp{};
    for (size_t i = 0; i < 6; ++i) {
      q_interp[i] = (1.0 - alpha) * q0[i] + alpha * q1[i];
    }
    if (engine.check_collision(q_interp, workspace)) {
      return false;
    }
  }
  return true;
}

}  // namespace

ProgramCompiler::ProgramCompiler(const lite6_kinematics::KinematicsEngine & engine)
: engine_(engine)
{
}

std::array<lite6_kinematics::JointLimit, 6> ProgramCompiler::motion_limits(bool is_impedance) const
{
  auto limits = engine_.get_joint_limits();
  if (is_impedance) {
    for (auto & lim : limits) {
      lim.max_vel = std::min(lim.max_vel, kImpedanceJointVelocityCap);
    }
  }
  return limits;
}

bool ProgramCompiler::verify_sampled_trajectory_1khz(
  const SampledTrajectory1kHz & sampled,
  bool check_singularity_along_path,
  std::vector<Diagnostic> & diags,
  bool is_impedance,
  bool enforce_jerk,
  const Cancellation & is_cancelled,
  size_t max_samples) const
{
  if (sampled.samples.size() < 2) {
    SourceLocation loc;
    if (!sampled.samples.empty()) {
      loc = sampled.samples.front().loc;
    }
    add_diag(
      diags, D::STAGE_PLANNING, loc, "ERR_TOO_FEW_SAMPLES",
      "Generated trajectory has fewer than 2 samples");
    return false;
  }
  if (sampled.samples.size() > max_samples) {
    add_diag(
      diags, D::STAGE_PLANNING, sampled.samples.front().loc, "ERR_PROGRAM_RESOURCE_LIMIT",
      "Compiled program exceeds maximum 1 kHz sample budget (" +
        std::to_string(kMaxProgramSamples1kHz) + " samples)");
    return false;
  }

  const auto limits = motion_limits(is_impedance);
  const double sing_thresh = engine_.get_singularity_threshold();
  auto workspace = engine_.collision_workspace();

  // Stage 4: Full 1 kHz Kinematic Limits Verification
  for (size_t k = 0; k < sampled.samples.size(); ++k) {
    const auto & s = sampled.samples[k];
    if (k % 32 == 0 && is_cancelled && is_cancelled()) {
      add_diag(diags, D::STAGE_PLANNING, s.loc, "ERR_CANCELLED", "Motion cancelled by supervisor");
      return false;
    }
    for (size_t i = 0; i < 6; ++i) {
      if (!std::isfinite(s.q[i]) || !std::isfinite(s.dq[i]) || !std::isfinite(s.ddq[i])) {
        add_diag(
          diags, D::STAGE_KINEMATIC_LIMIT, s.loc, "ERR_NONFINITE_SAMPLE",
          "Non-finite state on joint" + std::to_string(i + 1) +
            " at t=" + std::to_string(s.time_sec) + " s");
        return false;
      }
      const auto & lim = limits[i];
      if (s.q[i] < lim.min_pos - lite6_kinematics::tolerance::kTrajectoryPosition ||
          s.q[i] > lim.max_pos + lite6_kinematics::tolerance::kTrajectoryPosition) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(5)
            << "Joint position limit violated at t=" << s.time_sec << " s: joint" << (i + 1)
            << " position=" << s.q[i] << " rad outside [" << lim.min_pos << ", "
            << lim.max_pos << "] rad";
        add_diag(diags, D::STAGE_KINEMATIC_LIMIT, s.loc, "ERR_JOINT_POS_LIMIT", oss.str());
        return false;
      }
      if (std::abs(s.dq[i]) > lim.max_vel + lite6_kinematics::tolerance::kTrajectoryVelocity) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(5)
            << "Joint velocity limit violated at t=" << s.time_sec << " s: joint" << (i + 1)
            << " |dq|=" << std::abs(s.dq[i]) << " rad/s exceeds max_vel=" << lim.max_vel
            << " rad/s" << (is_impedance ? " (impedance block joint speed cap)" : "");
        add_diag(diags, D::STAGE_KINEMATIC_LIMIT, s.loc, "ERR_JOINT_VEL_LIMIT", oss.str());
        return false;
      }
      if (std::abs(s.ddq[i]) > lim.max_acc + lite6_kinematics::tolerance::kTrajectoryAcceleration) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(5)
            << "Joint acceleration limit violated at t=" << s.time_sec << " s: joint" << (i + 1)
            << " |ddq|=" << std::abs(s.ddq[i]) << " rad/s^2 exceeds max_acc=" << lim.max_acc
            << " rad/s^2";
        add_diag(diags, D::STAGE_KINEMATIC_LIMIT, s.loc, "ERR_JOINT_ACC_LIMIT", oss.str());
        return false;
      }
      if (k > 0) {
        const double dt = s.time_sec - sampled.samples[k - 1].time_sec;
        if (dt <= 1e-12) {
          add_diag(
            diags, D::STAGE_KINEMATIC_LIMIT, s.loc, "ERR_NONMONOTONE_TIME",
            "Non-monotone sample timestamp at index " + std::to_string(k));
          return false;
        }
        if (enforce_jerk) {
          const double jrk = (s.ddq[i] - sampled.samples[k - 1].ddq[i]) / dt;
          if (std::abs(jrk) > lim.max_jerk * 1.001 + 1e-3) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(3)
                << "Joint jerk limit violated at t=" << s.time_sec << " s: joint" << (i + 1)
                << " |jerk|=" << std::abs(jrk) << " rad/s^3 exceeds max_jerk=" << lim.max_jerk
                << " rad/s^3";
            add_diag(diags, D::STAGE_KINEMATIC_LIMIT, s.loc, "ERR_JOINT_JERK_LIMIT", oss.str());
            return false;
          }
        }
      }
    }

    if (check_singularity_along_path && (k % 10 == 0 || k + 1 == sampled.samples.size())) {
      const double sigma = engine_.check_singularity(s.q, workspace.data);
      if (sigma < sing_thresh) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(6)
            << "Kinematic singularity encountered at t=" << s.time_sec
            << " s: normalized Jacobian sigma_min=" << sigma
            << " < singularity_threshold=" << sing_thresh;
        add_diag(diags, D::STAGE_KINEMATIC_LIMIT, s.loc, "ERR_SINGULARITY", oss.str());
        return false;
      }
    }
  }

  // Stage 5: Full 1 kHz Coal Self & Environment Collision Verification (with 0.04 rad subdivision)
  std::string col_detail;
  if (engine_.check_collision(sampled.samples.front().q, workspace, &col_detail)) {
    add_diag(
      diags, D::STAGE_COLLISION, sampled.samples.front().loc, "ERR_COLLISION",
      "Collision at trajectory start (t=0.000 s): " + col_detail);
    return false;
  }

  for (size_t k = 1; k < sampled.samples.size(); ++k) {
    const auto & prev = sampled.samples[k - 1];
    const auto & curr = sampled.samples[k];
    if (k % 32 == 0 && is_cancelled && is_cancelled()) {
      add_diag(diags, D::STAGE_PLANNING, curr.loc, "ERR_CANCELLED", "Motion cancelled by supervisor");
      return false;
    }
    double max_step = 0.0;
    for (size_t i = 0; i < 6; ++i) {
      max_step = std::max(max_step, std::abs(curr.q[i] - prev.q[i]));
    }
    const int subdivs = std::max(1, static_cast<int>(std::ceil(max_step / 0.04)));
    for (int sub = 1; sub <= subdivs; ++sub) {
      const double alpha = static_cast<double>(sub) / static_cast<double>(subdivs);
      std::array<double, 6> q_interp{};
      for (size_t i = 0; i < 6; ++i) {
        q_interp[i] = (1.0 - alpha) * prev.q[i] + alpha * curr.q[i];
      }
      if (engine_.check_collision(q_interp, workspace, &col_detail)) {
        const double t_approx = prev.time_sec + alpha * (curr.time_sec - prev.time_sec);
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3)
            << col_detail << " at t=" << t_approx << " s (sample " << k << "/"
            << (sampled.samples.size() - 1) << ")";
        add_diag(diags, D::STAGE_COLLISION, curr.loc, "ERR_COLLISION", oss.str());
        return false;
      }
    }
  }

  return true;
}

bool ProgramCompiler::validate_and_clamp_start_joints(
  const std::array<double, 6> & q_in,
  const SourceLocation & loc,
  std::array<double, 6> & q_out,
  std::vector<Diagnostic> & diags) const
{
  const auto & limits = engine_.get_joint_limits();
  q_out = q_in;
  for (size_t i = 0; i < 6; ++i) {
    if (!std::isfinite(q_out[i]) ||
        q_out[i] < limits[i].min_pos - lite6_kinematics::tolerance::kObservedPosition ||
        q_out[i] > limits[i].max_pos + lite6_kinematics::tolerance::kObservedPosition) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(5)
          << "Initial robot joint" << (i + 1) << " position=" << q_out[i]
          << " rad is outside mechanical limits [" << limits[i].min_pos << ", "
          << limits[i].max_pos << "] rad";
      add_diag(diags, D::STAGE_KINEMATIC_LIMIT, loc, "ERR_START_JOINT_LIMIT", oss.str());
      return false;
    }
    q_out[i] = std::clamp(q_out[i], limits[i].min_pos, limits[i].max_pos);
  }
  std::string start_col_detail;
  if (engine_.check_collision(q_out, &start_col_detail)) {
    add_diag(
      diags, D::STAGE_COLLISION, loc, "ERR_START_COLLISION",
      "Start robot configuration is in collision: " + start_col_detail);
    return false;
  }
  return true;
}

bool ProgramCompiler::compile_cartesian_group(
  const std::vector<MotionStatement> & group,
  const std::array<double, 6> & start_q,
  bool is_impedance,
  const ImpedanceParams & imp_params,
  ExecutionBlock & out_block,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled,
  size_t max_samples) const
{
  if (is_cancelled && is_cancelled()) {
    add_diag(out_diagnostics, D::STAGE_PLANNING, group.front().loc, "ERR_CANCELLED",
      "Motion cancelled by supervisor");
    return false;
  }
  auto workspace = engine_.collision_workspace();
  const Eigen::Matrix4d start_pose = engine_.forward_pose(start_q, workspace.data);
  CompositeCartesianPath cart_path;
  SourceLocation err_loc = group.front().loc;
  std::string err_code, err_msg;
  std::vector<BlendWarning> blend_warnings;
  if (!cart_path.build(start_pose, group, err_loc, err_code, err_msg, &blend_warnings)) {
    add_diag(out_diagnostics, D::STAGE_PLANNING, err_loc, err_code, err_msg);
    return false;
  }
  for (const auto & w : blend_warnings) {
    add_warning(out_diagnostics, D::STAGE_PLANNING, w.loc, w.code, w.message);
  }

  // Warn when a 3-point MoveC passes a custom intermediate 'via' orientation that differs
  // from both endpoints and the SLERP trajectory, since only 'via' position defines the arc.
  Eigen::Matrix4d curr_pose = start_pose;
  for (const auto & st : group) {
    if (st.type == MotionCommandType::MOVE_L) {
      curr_pose = st.pose_target;
    } else if (st.type == MotionCommandType::MOVE_C_THREE_POINT) {
      if (st.via_has_orientation) {
        const Eigen::Matrix3d R0 = curr_pose.topLeftCorner<3, 3>();
        const Eigen::Matrix3d R1 = st.pose_target.topLeftCorner<3, 3>();
        const Eigen::Matrix3d Rv = st.pose_via.topLeftCorner<3, 3>();
        const Eigen::Vector3d p0 = curr_pose.topRightCorner<3, 1>();
        const Eigen::Vector3d pv = st.pose_via.topRightCorner<3, 1>();
        const Eigen::Vector3d p1 = st.pose_target.topRightCorner<3, 1>();
        const double d_a = (pv - p0).norm();
        const double d_b = (p1 - pv).norm();
        const double frac = (d_a + d_b > 1e-9) ? (d_a / (d_a + d_b)) : 0.5;
        const Eigen::AngleAxisd aa(R0.transpose() * R1);
        const Eigen::Matrix3d R_slerp =
          R0 * Eigen::AngleAxisd(frac * aa.angle(), aa.axis()).toRotationMatrix();
        if (rot_diff(Rv, R0) > 0.05 && rot_diff(Rv, R1) > 0.05 && rot_diff(Rv, R_slerp) > 0.05) {
          add_warning(
            out_diagnostics, D::STAGE_SEMANTIC, st.loc, "WARN_MOVEC_VIA_ORI_IGNORED",
            "MoveC 3-point 'via' orientation is ignored (only its XYZ position defines the arc; "
            "orientation interpolates smoothly from start to target). Pass via=[x, y, z] to omit orientation.");
        }
      }
      curr_pose = st.pose_target;
    } else if (st.type == MotionCommandType::MOVE_C_CENTER_ANGLE) {
      const Eigen::Vector3d p0 = curr_pose.topRightCorner<3, 1>();
      const Eigen::Vector3d ez = st.circle_axis.normalized();
      const Eigen::Vector3d rel = p0 - st.circle_center;
      const Eigen::Vector3d eff_center = st.circle_center + rel.dot(ez) * ez;
      const Eigen::Matrix3d R_rot =
        Eigen::AngleAxisd(st.circle_angle_rad, ez).toRotationMatrix();
      Eigen::Matrix4d next_pose = Eigen::Matrix4d::Identity();
      next_pose.topRightCorner<3, 1>() = eff_center + R_rot * (p0 - eff_center);
      next_pose.topLeftCorner<3, 3>() = st.has_explicit_target_ori ?
        st.circle_target_rot : (R_rot * curr_pose.topLeftCorner<3, 3>());
      curr_pose = next_pose;
    }
  }

  SampledTrajectory1kHz sampled;
  if (!plan_cartesian_path(
        cart_path, start_q, group.front().options, group.front().loc, is_impedance, sampled,
        out_diagnostics, is_cancelled, max_samples))
  {
    return false;
  }

  out_block = ExecutionBlock();
  out_block.source_kind = BlockSourceKind::CARTESIAN_GROUP;
  out_block.source_motions = group;
  out_block.cartesian_path = std::make_shared<CompositeCartesianPath>(std::move(cart_path));
  out_block.path_start_joints = start_q;
  populate_execution_block(sampled, is_impedance, imp_params, out_block);
  return true;
}

bool ProgramCompiler::build_cartesian_joint_path(
  const CartesianPath & cart_path,
  const std::array<double, 6> & start_q,
  C3JointSpline & out_path,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled) const
{
  const auto & model = engine_.get_pin_model();
  const auto tcp = engine_.tcp_frame_id();
  auto workspace = engine_.collision_workspace();
  auto & data = workspace.data;
  const double S = cart_path.total_length();
  const double sing_thresh = engine_.get_singularity_threshold();

  // Knots always include the piece boundaries, where higher path derivatives may jump.
  std::vector<double> breaks{0.0};
  for (double b : cart_path.piece_boundaries()) {
    breaks.push_back(b);
  }
  breaks.push_back(1.0);

  // Septic Hermite interpolation with exact derivatives converges as O(h^8): start from
  // 5 mm knots and split only the intervals whose residual check fails, caching all
  // previously solved knots across refinement passes.
  constexpr double kKnotStep = 0.005;          // m of pseudo arc length
  constexpr double kResidualPos = 5e-6;        // m
  constexpr double kResidualRot = 5e-5;        // rad
  constexpr size_t kMaxKnots = 8000;

  struct Knot
  {
    double u = 0.0;
    Vec6 q = Vec6::Zero();
    Vec6 m1 = Vec6::Zero();
    Vec6 m2 = Vec6::Zero();
    Vec6 m3 = Vec6::Zero();
    bool solved = false;
    bool m3_valid = false;
  };

  if (!std::isfinite(S) || S < 0.0) {
    add_diag(
      out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(0.0).loc,
      "ERR_PATH_TOO_LONG", "Cartesian path length is invalid or non-finite");
    return false;
  }

  std::vector<size_t> piece_sub_counts;
  piece_sub_counts.reserve(breaks.size());
  size_t estimated_knots = 1;
  for (size_t b = 0; b + 1 < breaks.size(); ++b) {
    const double span = breaks[b + 1] - breaks[b];
    const double raw_sub = std::ceil(span * S / kKnotStep);
    if (!std::isfinite(raw_sub) || raw_sub > static_cast<double>(kMaxKnots)) {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(0.0).loc,
        "ERR_PATH_TOO_LONG", "Cartesian path requires too many IK knots");
      return false;
    }
    const size_t n_sub = std::max<size_t>(2, static_cast<size_t>(raw_sub));
    if (n_sub > kMaxKnots - estimated_knots) {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(0.0).loc,
        "ERR_PATH_TOO_LONG", "Cartesian path requires too many IK knots");
      return false;
    }
    estimated_knots += n_sub;
    piece_sub_counts.push_back(n_sub);
  }

  std::vector<Knot> knots;
  knots.reserve(estimated_knots);
  for (size_t b = 0; b + 1 < breaks.size(); ++b) {
    const double span = breaks[b + 1] - breaks[b];
    const size_t n_sub = piece_sub_counts[b];
    for (size_t k = 0; k < n_sub; ++k) {
      Knot kn;
      kn.u = breaks[b] + span * static_cast<double>(k) / static_cast<double>(n_sub);
      knots.push_back(kn);
    }
  }
  {
    Knot end_kn;
    end_kn.u = 1.0;
    knots.push_back(end_kn);
  }

  double worst_p = 0.0, worst_r = 0.0, worst_u = 0.0;
  for (int refine = 0; refine < 6; ++refine) {
    if (is_cancelled && is_cancelled()) {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(0.0).loc,
        "ERR_CANCELLED", "Motion cancelled by supervisor");
      return false;
    }
    if (knots.size() > kMaxKnots) {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(0.0).loc,
        "ERR_PATH_TOO_LONG", "Cartesian path requires too many IK knots");
      return false;
    }
    const size_t n = knots.size();
    for (size_t k = 0; k < n; ++k) {
      if (k % 8 == 0 && is_cancelled && is_cancelled()) {
        add_diag(
          out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(knots[k].u).loc,
          "ERR_CANCELLED", "Motion cancelled by supervisor");
        return false;
      }
      if (knots[k].solved) {
        continue;
      }
      const CartesianSample cs = cart_path.eval_normalized(knots[k].u);
      Vec6 v1, v2;
      cartesian_derivatives(cs, v1, v2);
      if (k == 0) {
        if (!newton_ik(model, data, tcp, cs.pose, to_vec6(start_q), knots[k].q)) {
          add_diag(
            out_diagnostics, D::STAGE_PLANNING, cs.loc, "ERR_NO_IK_SOLUTION",
            "Path start pose is not reachable from the start configuration");
          return false;
        }
      } else {
        Vec6 predicted;
        if (refine > 0) {
          Vec6 dummy1, dummy2, dummy3;
          out_path.eval(knots[k].u, predicted, dummy1, dummy2, dummy3);
        } else {
          const double du = knots[k].u - knots[k - 1].u;
          predicted = knots[k - 1].q + du * (knots[k - 1].m1 + 0.5 * du * knots[k - 1].m2);
        }
        // Try fast Newton refinement from the continuous predictor first on refinement passes;
        // verify limits, collision, and branch continuity before accepting.
        bool got_ik = false;
        if (refine > 0 && newton_ik(model, data, tcp, cs.pose, predicted, knots[k].q)) {
          const auto q_arr = to_array(knots[k].q);
          if (engine_.joint_valid(q_arr) && !engine_.check_collision(q_arr, workspace)) {
            got_ik = true;
          }
        }
        if (!got_ik) {
          std::vector<std::array<double, 6>> sols;
          lite6_kinematics::IKDiagnostics ik_diag;
          const auto status = engine_.solve_optimal_ik(
            cs.pose, to_array(predicted), sols, /*continuous=*/true, workspace, &ik_diag);
          if (status != IKResult::SUCCESS) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(4)
                << "Cartesian IK failed at path progress " << (100.0 * knots[k].u) << "% (xyz=["
                << cs.pose(0, 3) << ", " << cs.pose(1, 3) << ", " << cs.pose(2, 3)
                << "] m): " << ik_diag.summary();
            add_diag(
              out_diagnostics, D::STAGE_PLANNING, cs.loc, ik_error_code(status), oss.str());
            return false;
          }
          if (!newton_ik(model, data, tcp, cs.pose, to_vec6(sols.front()), knots[k].q)) {
            knots[k].q = to_vec6(sols.front());
          }
        }
        if ((knots[k].q - predicted).cwiseAbs().maxCoeff() >
            0.05 + 0.5 * (knots[k].q - knots[k - 1].q).cwiseAbs().maxCoeff())
        {
          add_diag(
            out_diagnostics, D::STAGE_PLANNING, cs.loc, "ERR_QUADRANT_JUMP",
            "IK branch discontinuity along Cartesian path at progress " +
              std::to_string(100.0 * knots[k].u) + "%");
          return false;
        }
      }
      if (engine_.check_singularity(to_array(knots[k].q), data) < sing_thresh ||
          !differential_kinematics(model, data, tcp, knots[k].q, v1, v2, knots[k].m1, knots[k].m2))
      {
        add_diag(
          out_diagnostics, D::STAGE_KINEMATIC_LIMIT, cs.loc, "ERR_SINGULARITY",
          "Kinematic singularity on Cartesian path at progress " +
            std::to_string(100.0 * knots[k].u) + "%");
        return false;
      }
      knots[k].solved = true;
      knots[k].m3_valid = false;
      if (k > 0) {
        knots[k - 1].m3_valid = false;
      }
      if (k + 1 < n) {
        knots[k + 1].m3_valid = false;
      }
    }

    // Differentiate analytic d2q/du2 at new or affected knots for the C^3 spline.
    // This is a local smoothing approximation at discontinuous C^2 angular-jerk knots.
    auto q2_at = [&](size_t k, double uu, Vec6 & out) -> bool {
      const double du = uu - knots[k].u;
      const Vec6 guess = knots[k].q + du * (knots[k].m1 + 0.5 * du * knots[k].m2);
      const CartesianSample cs = cart_path.eval_normalized(uu);
      Vec6 qq, v1, v2, q1;
      cartesian_derivatives(cs, v1, v2);
      return newton_ik(model, data, tcp, cs.pose, guess, qq) &&
             differential_kinematics(model, data, tcp, qq, v1, v2, q1, out);
    };
    for (size_t k = 0; k < n; ++k) {
      if (k % 16 == 0 && is_cancelled && is_cancelled()) {
        add_diag(
          out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(knots[k].u).loc,
          "ERR_CANCELLED", "Motion cancelled by supervisor");
        return false;
      }
      if (knots[k].m3_valid) {
        continue;
      }
      const double gap_l = k > 0 ? knots[k].u - knots[k - 1].u : 1.0;
      const double gap_r = k + 1 < n ? knots[k + 1].u - knots[k].u : 1.0;
      const double h = std::max(
        1e-8, std::min({std::max(1e-4 / S, 1e-5), 0.25 * gap_l, 0.25 * gap_r}));
      Vec6 a, b;
      bool ok = false;
      if (k == 0) {
        ok = q2_at(k, knots[k].u + h, a) && q2_at(k, knots[k].u + 2.0 * h, b);
        knots[k].m3 = (-3.0 * knots[k].m2 + 4.0 * a - b) / (2.0 * h);
      } else if (k + 1 == n) {
        ok = q2_at(k, knots[k].u - h, a) && q2_at(k, knots[k].u - 2.0 * h, b);
        knots[k].m3 = (3.0 * knots[k].m2 - 4.0 * a + b) / (2.0 * h);
      } else {
        ok = q2_at(k, knots[k].u + h, a) && q2_at(k, knots[k].u - h, b);
        knots[k].m3 = (a - b) / (2.0 * h);
      }
      if (!ok || !knots[k].m3.allFinite()) {
        add_diag(
          out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(knots[k].u).loc,
          "ERR_SINGULARITY", "Differential kinematics failed near path progress " +
            std::to_string(100.0 * knots[k].u) + "%");
        return false;
      }
      knots[k].m3_valid = true;
    }

    std::vector<double> u_vec(n);
    std::vector<Vec6> q_vec(n), m1_vec(n), m2_vec(n), m3_vec(n);
    for (size_t k = 0; k < n; ++k) {
      u_vec[k] = knots[k].u;
      q_vec[k] = knots[k].q;
      m1_vec[k] = knots[k].m1;
      m2_vec[k] = knots[k].m2;
      m3_vec[k] = knots[k].m3;
    }
    out_path.build_hermite(q_vec, m1_vec, m2_vec, m3_vec, u_vec);

    // Residual of the joint path against the exact Cartesian path between knots.
    std::vector<Knot> refined;
    refined.reserve(n + n / 4);
    refined.push_back(knots.front());
    bool accurate = true;
    worst_p = worst_r = 0.0;
    for (size_t k = 0; k + 1 < n; ++k) {
      if (k % 16 == 0 && is_cancelled && is_cancelled()) {
        add_diag(
          out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(knots[k].u).loc,
          "ERR_CANCELLED", "Motion cancelled by supervisor");
        return false;
      }
      bool interval_ok = true;
      for (double frac : {0.25, 0.5, 0.75}) {
        const double um = knots[k].u + frac * (knots[k + 1].u - knots[k].u);
        Vec6 qm, q1, q2, q3;
        out_path.eval(um, qm, q1, q2, q3);
        const Eigen::Matrix4d fk = engine_.forward_pose(to_array(qm), data);
        const CartesianSample ref = cart_path.eval_normalized(um);
        const double p_err = (fk.topRightCorner<3, 1>() - ref.pose.topRightCorner<3, 1>()).norm();
        const double r_err = rot_diff(fk.topLeftCorner<3, 3>(), ref.pose.topLeftCorner<3, 3>());
        if (p_err > kResidualPos || r_err > kResidualRot) {
          interval_ok = false;
          if (p_err / kResidualPos + r_err / kResidualRot > worst_p / kResidualPos + worst_r / kResidualRot) {
            worst_p = p_err;
            worst_r = r_err;
            worst_u = um;
          }
        }
      }
      if (!interval_ok) {
        accurate = false;
        Knot mid_kn;
        mid_kn.u = 0.5 * (knots[k].u + knots[k + 1].u);
        refined.push_back(mid_kn);
      }
      refined.push_back(knots[k + 1]);
    }
    if (accurate) {
      return true;
    }
    knots.swap(refined);
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6)
      << "Joint path deviates from the Cartesian path at " << (100.0 * worst_u)
      << "% (pos_err=" << worst_p << " m, rot_err=" << worst_r << " rad) after knot refinement";
  add_diag(
    out_diagnostics, D::STAGE_PLANNING, cart_path.eval_normalized(worst_u).loc,
    "ERR_SPLINE_RESIDUAL", oss.str());
  return false;
}

bool ProgramCompiler::plan_cartesian_path(
  const CartesianPath & cart_path,
  const std::array<double, 6> & start_q,
  const MotionOptions & default_options,
  const SourceLocation & default_loc,
  bool is_impedance,
  SampledTrajectory1kHz & out_sampled,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled,
  size_t max_samples) const
{
  C3JointSpline joint_path;
  if (!build_cartesian_joint_path(cart_path, start_q, joint_path, out_diagnostics, is_cancelled)) {
    return false;
  }
  std::string topp_err;
  std::vector<std::string> topp_warnings;
  TOPPSolveOptions topp_opts;
  topp_opts.is_cancelled = is_cancelled;
  if (!TOPPJerkSolver::solve(
        joint_path, &cart_path, motion_limits(is_impedance), engine_.get_cartesian_limits(),
        default_options.vel_scale, default_options.acc_scale, default_options.jerk_scale,
        default_loc, out_sampled, topp_err, &topp_warnings, topp_opts))
  {
    const bool was_cancelled = (is_cancelled && is_cancelled());
    add_diag(
      out_diagnostics, D::STAGE_PLANNING, default_loc,
      was_cancelled ? "ERR_CANCELLED" : "ERR_TOPP_SOLVER", topp_err);
    return false;
  }
  for (const auto & w : topp_warnings) {
    add_warning(out_diagnostics, D::STAGE_PLANNING, default_loc, "WARN_TOPP_SUBOPTIMAL", w);
  }
  return verify_sampled_trajectory_1khz(
    out_sampled, /*check_singularity=*/true, out_diagnostics, is_impedance,
    /*enforce_jerk=*/true, is_cancelled, max_samples);
}

double ProgramCompiler::tcp_blend_trim(
  const std::array<double, 6> & corner_q,
  const std::array<double, 6> & neighbor_q,
  double blend_radius) const
{
  if (!(blend_radius > 1e-9)) {
    return 0.0;
  }
  auto workspace = engine_.collision_workspace();
  const Vec6 c = to_vec6(corner_q);
  const Vec6 d = to_vec6(neighbor_q) - c;
  const double len = d.norm();
  if (len < 1e-12) {
    return 0.0;
  }
  const Vec6 e = d / len;
  const double d_max = 0.45 * len;

  // Measure strictly monotonic cumulative TCP pseudo-arc-length (combining translation [m]
  // and kCharLength * rotation [m]) along the joint line from corner_q toward neighbor_q.
  // This handles pure-orientation joint moves and >180 deg rotations without non-monotonicity.
  const int steps = std::max(16, static_cast<int>(std::ceil(d_max / 0.02)));
  Eigen::Matrix4d prev_fk = engine_.forward_pose(corner_q, workspace.data);
  double prev_s = 0.0;
  double acc_len = 0.0;

  for (int k = 1; k <= steps; ++k) {
    const double s = d_max * static_cast<double>(k) / steps;
    const Eigen::Matrix4d curr_fk = engine_.forward_pose(to_array(c + s * e), workspace.data);
    const double dp = (curr_fk.topRightCorner<3, 1>() - prev_fk.topRightCorner<3, 1>()).norm();
    const double dr = rot_diff(prev_fk.topLeftCorner<3, 3>(), curr_fk.topLeftCorner<3, 3>());
    const double seg_len = std::max(dp, kCharLength * dr);
    if (acc_len + seg_len >= blend_radius) {
      // Refine within this small monotonic subinterval [prev_s, s].
      const double rem = blend_radius - acc_len;
      double lo = prev_s;
      double hi = s;
      for (int it = 0; it < 24; ++it) {
        const double mid = 0.5 * (lo + hi);
        const Eigen::Matrix4d fk_m = engine_.forward_pose(to_array(c + mid * e), workspace.data);
        const double sub_p = (fk_m.topRightCorner<3, 1>() - prev_fk.topRightCorner<3, 1>()).norm();
        const double sub_r = rot_diff(prev_fk.topLeftCorner<3, 3>(), fk_m.topLeftCorner<3, 3>());
        (std::max(sub_p, kCharLength * sub_r) < rem ? lo : hi) = mid;
      }
      return 0.5 * (lo + hi);
    }
    acc_len += seg_len;
    prev_fk = curr_fk;
    prev_s = s;
  }
  return d_max;
}

double ProgramCompiler::tcp_arc_length_at_joint_trim(
  const std::array<double, 6> & corner_q,
  const std::array<double, 6> & neighbor_q,
  double joint_trim) const
{
  if (!(joint_trim > 1e-12)) {
    return 0.0;
  }
  auto workspace = engine_.collision_workspace();
  const Vec6 c = to_vec6(corner_q);
  const Vec6 d = to_vec6(neighbor_q) - c;
  const double len = d.norm();
  if (len < 1e-12) {
    return 0.0;
  }
  const double s_end = std::min(joint_trim, len);
  const Vec6 e = d / len;
  const int steps = std::max(16, static_cast<int>(std::ceil(s_end / 0.02)));
  Eigen::Matrix4d prev_fk = engine_.forward_pose(corner_q, workspace.data);
  double acc_len = 0.0;
  for (int k = 1; k <= steps; ++k) {
    const double s = s_end * static_cast<double>(k) / steps;
    const Eigen::Matrix4d curr_fk = engine_.forward_pose(to_array(c + s * e), workspace.data);
    const double dp = (curr_fk.topRightCorner<3, 1>() - prev_fk.topRightCorner<3, 1>()).norm();
    const double dr = rot_diff(prev_fk.topLeftCorner<3, 3>(), curr_fk.topLeftCorner<3, 3>());
    acc_len += std::max(dp, kCharLength * dr);
    prev_fk = curr_fk;
  }
  return acc_len;
}

bool ProgramCompiler::build_joint_group_path(
  const std::vector<MotionStatement> & group,
  const std::array<double, 6> & start_q,
  std::vector<std::array<double, 6>> & out_waypoints,
  JointCompositePath & out_path,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled) const
{
  const auto & limits = engine_.get_joint_limits();
  auto workspace = engine_.collision_workspace();
  std::vector<std::array<double, 6>> raw_waypoints;
  raw_waypoints.reserve(group.size() + 1);
  raw_waypoints.push_back(start_q);

  for (const auto & st : group) {
    if (is_cancelled && is_cancelled()) {
      add_diag(out_diagnostics, D::STAGE_PLANNING, st.loc, "ERR_CANCELLED",
        "Motion cancelled by supervisor");
      return false;
    }
    if (st.type == MotionCommandType::MOVE_J) {
      std::array<double, 6> clamped_target = st.joint_target;
      for (size_t i = 0; i < 6; ++i) {
        if (!std::isfinite(clamped_target[i])) {
          add_diag(
            out_diagnostics, D::STAGE_KINEMATIC_LIMIT, st.loc, "ERR_NONFINITE_SAMPLE",
            "MoveJ target joint" + std::to_string(i + 1) + " position is not finite");
          return false;
        }
        if (clamped_target[i] < limits[i].min_pos - lite6_kinematics::tolerance::kJointPosition ||
            clamped_target[i] > limits[i].max_pos + lite6_kinematics::tolerance::kJointPosition) {
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(5)
              << "MoveJ target violates joint" << (i + 1) << " position limit: value="
              << clamped_target[i] << " rad, allowed range=[" << limits[i].min_pos << ", "
              << limits[i].max_pos << "] rad";
          add_diag(
            out_diagnostics, D::STAGE_KINEMATIC_LIMIT, st.loc, "ERR_JOINT_POS_LIMIT", oss.str());
          return false;
        }
        clamped_target[i] = std::clamp(clamped_target[i], limits[i].min_pos, limits[i].max_pos);
      }
      std::string col_detail;
      if (engine_.check_collision(clamped_target, workspace, &col_detail)) {
        add_diag(
          out_diagnostics, D::STAGE_COLLISION, st.loc, "ERR_COLLISION",
          "MoveJ target configuration is in collision: " + col_detail);
        return false;
      }
      raw_waypoints.push_back(clamped_target);
    } else {
      // MoveP: resolve Cartesian target via optimal IK relative to previous waypoint,
      // trying alternative IK branches in cost order if the closest branch collides along
      // the straight joint-space route.
      std::vector<std::array<double, 6>> sols;
      lite6_kinematics::IKDiagnostics ik_diag;
      const auto status = engine_.solve_optimal_ik(
        st.pose_target, raw_waypoints.back(), sols, /*continuous=*/false, workspace, &ik_diag);
      if (status != IKResult::SUCCESS) {
        add_diag(
          out_diagnostics, D::STAGE_PLANNING, st.loc, ik_error_code(status),
          "MoveP target IK failed: " + ik_diag.summary());
        return false;
      }
      std::array<double, 6> chosen = sols.front();
      for (const auto & cand : sols) {
        if (is_cancelled && is_cancelled()) {
          add_diag(out_diagnostics, D::STAGE_PLANNING, st.loc, "ERR_CANCELLED",
            "Motion cancelled by supervisor");
          return false;
        }
        if (segment_collision_free(engine_, workspace, raw_waypoints.back(), cand)) {
          chosen = cand;
          break;
        }
      }
      raw_waypoints.push_back(chosen);
    }
  }

  // Filter redundant zero-length segments inside multi-statement blended groups.
  out_waypoints.clear();
  out_waypoints.push_back(raw_waypoints.front());
  std::vector<MotionOptions> opts;
  std::vector<SourceLocation> locs;
  for (size_t i = 0; i < group.size(); ++i) {
    const Vec6 d = to_vec6(raw_waypoints[i + 1]) - to_vec6(out_waypoints.back());
    if (group.size() > 1 && d.norm() < 1e-9) {
      const double st_blend = (i + 1 < group.size()) ? group[i].options.blend_radius : 0.0;
      if (!opts.empty()) {
        const double prev_req = opts.back().blend_radius;
        const double eff = (i + 1 < group.size()) ?
          std::min(prev_req, st_blend) :
          0.0;
        if (prev_req > 1e-5 && eff < prev_req - 1e-5) {
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(4)
              << "Joint blend radius " << (eff <= 1e-5 ? "ignored" : "clamped")
              << " because following joint move is zero-length (requested=" << prev_req
              << " m, effective=" << eff << " m)";
          add_warning(
            out_diagnostics, D::STAGE_PLANNING, locs.back(),
            eff <= 1e-5 ? "WARN_BLEND_IGNORED" : "WARN_BLEND_CLAMPED", oss.str());
        }
        opts.back().blend_radius = eff;
      }
      if (st_blend > 1e-5) {
        const double eff_st = opts.empty() ? 0.0 : opts.back().blend_radius;
        if (eff_st < st_blend - 1e-5) {
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(4)
              << "Joint blend radius " << (eff_st <= 1e-5 ? "ignored" : "clamped")
              << " on skipped zero-length joint move (requested=" << st_blend
              << " m, effective=" << eff_st << " m)";
          add_warning(
            out_diagnostics, D::STAGE_PLANNING, group[i].loc,
            eff_st <= 1e-5 ? "WARN_BLEND_IGNORED" : "WARN_BLEND_CLAMPED", oss.str());
        }
      }
      continue;
    }
    out_waypoints.push_back(raw_waypoints[i + 1]);
    opts.push_back(group[i].options);
    locs.push_back(group[i].loc);
  }
  if (out_waypoints.size() == 1) {
    // All statements in the group were zero-length: preserve one stationary segment.
    out_waypoints.push_back(raw_waypoints.back());
    opts.push_back(group.back().options);
    locs.push_back(group.back().loc);
  }
  if (out_waypoints.size() <= 2) {
    return true;
  }

  // Explicit corner blends sized by the TCP blend radius of the statement ending there.
  std::vector<JointCompositePath::Corner> corners;
  for (size_t k = 1; k + 1 < out_waypoints.size(); ++k) {
    const double r = opts[k - 1].blend_radius;
    JointCompositePath::Corner c;
    c.trim_in = tcp_blend_trim(out_waypoints[k], out_waypoints[k - 1], r);
    c.trim_out = tcp_blend_trim(out_waypoints[k], out_waypoints[k + 1], r);
    corners.push_back(c);
  }
  std::string err;
  std::vector<double> corner_trims;
  if (!out_path.build(out_waypoints, opts, locs, corners, err, &corner_trims)) {
    add_diag(out_diagnostics, D::STAGE_PLANNING, group.front().loc, "ERR_JOINT_PATH", err);
    return false;
  }

  // Warn whenever the 45% segment cap or symmetric min(trim_in, trim_out) clamp reduces
  // the achieved TCP blend distance below the requested blend_radius.
  for (size_t k = 1; k + 1 < out_waypoints.size(); ++k) {
    const double r = opts[k - 1].blend_radius;
    if (r <= 1e-5) {
      continue;
    }
    const double d_eff = (k - 1 < corner_trims.size()) ? corner_trims[k - 1] : 0.0;
    const double tcp_in = tcp_arc_length_at_joint_trim(out_waypoints[k], out_waypoints[k - 1], d_eff);
    const double tcp_out = tcp_arc_length_at_joint_trim(out_waypoints[k], out_waypoints[k + 1], d_eff);
    const double eff_tcp = std::min(tcp_in, tcp_out);
    if (d_eff <= 1e-12 || eff_tcp < r - 2e-4) {
      const double len_in = (to_vec6(out_waypoints[k]) - to_vec6(out_waypoints[k - 1])).norm();
      const double len_out = (to_vec6(out_waypoints[k + 1]) - to_vec6(out_waypoints[k])).norm();
      const bool hit_cap = (d_eff >= 0.45 * std::min(len_in, len_out) - 1e-6);
      const bool hit_sym = (std::abs(corners[k - 1].trim_in - corners[k - 1].trim_out) > 1e-5);
      std::string cause;
      if (hit_cap && hit_sym) {
        cause = "45% segment cap and symmetric joint trim clamp";
      } else if (hit_cap) {
        cause = "45% adjacent segment length cap";
      } else {
        cause = "symmetric min(trim_in, trim_out) joint blend clamp";
      }
      const bool ignored = (eff_tcp <= 1e-5);
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(4)
          << "Joint blend radius " << (ignored ? "ignored" : "clamped") << " by " << cause
          << " (requested=" << r << " m, effective TCP=" << eff_tcp
          << " m; in=" << tcp_in << " m, out=" << tcp_out << " m)";
      add_warning(
        out_diagnostics, D::STAGE_PLANNING, locs[k - 1],
        ignored ? "WARN_BLEND_IGNORED" : "WARN_BLEND_CLAMPED", oss.str());
    }
  }
  return true;
}

bool ProgramCompiler::compile_joint_group(
  const std::vector<MotionStatement> & group,
  const std::array<double, 6> & start_q,
  ExecutionBlock & out_block,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled,
  size_t max_samples) const
{
  std::vector<std::array<double, 6>> waypoints;
  JointCompositePath path;
  if (!build_joint_group_path(group, start_q, waypoints, path, out_diagnostics, is_cancelled)) {
    return false;
  }

  SampledTrajectory1kHz sampled;
  if (waypoints.size() <= 2) {
    // Single PTP motion (or collapsed single segment): phase-synchronized time-optimal S-curve.
    const auto & st = group.front();
    MultiAxisSCurve scurve;
    scurve.build(
      start_q, waypoints.back(), engine_.get_joint_limits(),
      st.options.vel_scale, st.options.acc_scale, st.options.jerk_scale);
    constexpr double kMaxSCurveDurationSec = 300.0;
    if (!std::isfinite(scurve.duration()) || scurve.duration() <= 0.0 ||
        scurve.duration() > kMaxSCurveDurationSec)
    {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, st.loc, "ERR_DURATION_LIMIT",
        "Computed S-curve trajectory duration=" + std::to_string(scurve.duration()) +
          " s exceeds 300 s limit");
      return false;
    }
    const size_t est_samples =
      static_cast<size_t>(std::max(1LL, std::llround(scurve.duration() * 1000.0))) + 1;
    if (est_samples > max_samples) {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, st.loc, "ERR_PROGRAM_RESOURCE_LIMIT",
        "Compiled program exceeds maximum 1 kHz sample budget (" +
          std::to_string(kMaxProgramSamples1kHz) + " samples)");
      return false;
    }
    bool cancelled = false;
    sampled = scurve_samples(scurve, st.loc, 0.0, 1.0, is_cancelled, &cancelled);
    if (cancelled) {
      add_diag(out_diagnostics, D::STAGE_PLANNING, st.loc, "ERR_CANCELLED",
        "Motion cancelled by supervisor");
      return false;
    }
  } else {
    std::string topp_err;
    std::vector<std::string> topp_warnings;
    TOPPSolveOptions topp_opts;
    topp_opts.is_cancelled = is_cancelled;
    if (!TOPPJerkSolver::solve(
          path, nullptr, engine_.get_joint_limits(), engine_.get_cartesian_limits(),
          group.front().options.vel_scale, group.front().options.acc_scale,
          group.front().options.jerk_scale, group.front().loc, sampled, topp_err,
          &topp_warnings, topp_opts))
    {
      const bool was_cancelled = (is_cancelled && is_cancelled());
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, group.front().loc,
        was_cancelled ? "ERR_CANCELLED" : "ERR_TOPP_SOLVER", topp_err);
      return false;
    }
    for (const auto & w : topp_warnings) {
      add_warning(
        out_diagnostics, D::STAGE_PLANNING, group.front().loc, "WARN_TOPP_SUBOPTIMAL", w);
    }
  }

  if (!verify_sampled_trajectory_1khz(
        sampled, /*check_singularity=*/false, out_diagnostics,
        /*is_impedance=*/false, /*enforce_jerk=*/true, is_cancelled, max_samples))
  {
    return false;
  }

  out_block = ExecutionBlock();
  out_block.source_kind = BlockSourceKind::JOINT_GROUP;
  out_block.source_motions = group;
  out_block.path_start_joints = start_q;
  populate_execution_block(sampled, false, ImpedanceParams{}, out_block);
  return true;
}

bool ProgramCompiler::compile_pva_statement(
  const MovePVAStatement & pva,
  const std::array<double, 6> & start_q,
  bool is_impedance,
  const ImpedanceParams & imp_params,
  ExecutionBlock & out_block,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled,
  size_t max_samples) const
{
  if (is_cancelled && is_cancelled()) {
    add_diag(
      out_diagnostics, D::STAGE_PLANNING, pva.loc, "ERR_CANCELLED",
      "Motion cancelled by supervisor");
    return false;
  }
  const auto limits = motion_limits(is_impedance);
  const auto & cart_limits = engine_.get_cartesian_limits();
  auto workspace = engine_.collision_workspace();
  const size_t M = pva.waypoints.size();

  // Warn whenever the user supplies non-zero terminal velocity or acceleration on the final
  // MovePVA waypoint, since controller settling requires ending at rest (v=0, a=0).
  {
    const auto & last_wp = pva.waypoints.back();
    bool last_nonzero_va = false;
    if (last_wp.velocity.has_value()) {
      for (double v : *last_wp.velocity) {
        if (std::abs(v) > 1e-9) {
          last_nonzero_va = true;
          break;
        }
      }
    }
    if (!last_nonzero_va && last_wp.acceleration.has_value()) {
      for (double a : *last_wp.acceleration) {
        if (std::abs(a) > 1e-9) {
          last_nonzero_va = true;
          break;
        }
      }
    }
    if (last_nonzero_va) {
      add_warning(
        out_diagnostics, D::STAGE_SEMANTIC, last_wp.loc, "WARN_PVA_FINAL_NONZERO_VA",
        "Final MovePVA waypoint must terminate at rest (v=0, a=0) for safe controller settling; "
        "non-zero terminal velocity/acceleration was clamped to zero");
    }
  }

  bool any_vel_or_acc_or_dt = false;
  for (size_t k = 0; k < M; ++k) {
    const auto & wp = pva.waypoints[k];
    if (wp.dt.has_value()) {
      any_vel_or_acc_or_dt = true;
      break;
    }
    // Terminal rest (v=0, a=0) is mandatory on the final waypoint (any non-zero terminal v/a
    // was already warned and clamped to zero above), so only interior waypoints' v/a or any dt
    // should route away from pure-(P) TOPP / S-curve planning.
    if (k + 1 < M && (wp.velocity.has_value() || wp.acceleration.has_value())) {
      any_vel_or_acc_or_dt = true;
      break;
    }
  }

  SampledTrajectory1kHz sampled;

  if (pva.space == SpaceType::CARTESIAN) {
    // Pure (P) Cartesian MovePVA: interpolate directly in SE(3) via C3CartesianSpline and
    // run 3rd-order TOPP with full Cartesian and joint kinematic limits.
    if (!any_vel_or_acc_or_dt) {
      std::vector<Eigen::Matrix4d> poses;
      std::vector<SourceLocation> seg_locs;
      poses.reserve(M + 1);
      seg_locs.reserve(M);
      poses.push_back(engine_.forward_pose(start_q, workspace.data));
      for (const auto & wp : pva.waypoints) {
        poses.push_back(wp.cart_pose);
        seg_locs.push_back(wp.loc);
      }
      C3CartesianSpline cart_spline;
      std::string spline_err;
      if (!cart_spline.build(poses, seg_locs, pva.options, spline_err)) {
        add_diag(out_diagnostics, D::STAGE_PLANNING, pva.loc, "ERR_PVA_CARTESIAN_SPLINE", spline_err);
        return false;
      }
      if (!plan_cartesian_path(
            cart_spline, start_q, pva.options, pva.loc, is_impedance, sampled, out_diagnostics,
            is_cancelled, max_samples))
      {
        return false;
      }
      out_block = ExecutionBlock();
      out_block.source_kind = BlockSourceKind::MOVE_PVA;
      out_block.source_pva = pva;
      out_block.cartesian_path = std::make_shared<C3CartesianSpline>(std::move(cart_spline));
      out_block.path_start_joints = start_q;
      populate_execution_block(sampled, is_impedance, imp_params, out_block);
      return true;
    }

    // Solve explicit Cartesian PVA/dt by adaptive joint-space cubic collocation
    // with Pinocchio derivatives, singularity constraints and 1 kHz verification.
    std::vector<CartesianCollocationWaypoint> coll_wps;
    coll_wps.reserve(M);
    for (size_t k = 0; k < M; ++k) {
      const auto & wp = pva.waypoints[k];
      CartesianCollocationWaypoint cwp;
      cwp.loc = wp.loc;
      cwp.pose = wp.cart_pose;
      if (k + 1 < M) {
        cwp.velocity = wp.velocity;
        cwp.acceleration = wp.acceleration;
      }
      cwp.dt = wp.dt;
      coll_wps.push_back(std::move(cwp));
    }

    CartesianCollocationResult coll_res;
    if (!CartesianCollocationSolver::solve(
          engine_, start_q, coll_wps, limits, cart_limits, pva.options,
          coll_res, out_diagnostics, is_cancelled))
    {
      return false;
    }

    sampled = std::move(coll_res.trajectory);
    if (!verify_sampled_trajectory_1khz(
          sampled, /*check_singularity=*/true, out_diagnostics, is_impedance, true, is_cancelled,
          max_samples))
    {
      return false;
    }

    out_block = ExecutionBlock();
    out_block.source_kind = BlockSourceKind::MOVE_PVA;
    out_block.source_pva = pva;
    out_block.cartesian_path = std::move(coll_res.cartesian_path);
    out_block.path_start_joints = start_q;
    populate_execution_block(sampled, is_impedance, imp_params, out_block);
    return true;
  }

  // SpaceType::JOINT MovePVA
  std::vector<std::array<double, 6>> q_nodes(M + 1);
  q_nodes[0] = start_q;
  for (size_t k = 0; k < M; ++k) {
    const auto & wp = pva.waypoints[k];
    for (size_t i = 0; i < 6; ++i) {
      if (wp.joint_pos[i] < limits[i].min_pos - lite6_kinematics::tolerance::kJointPosition ||
          wp.joint_pos[i] > limits[i].max_pos + lite6_kinematics::tolerance::kJointPosition) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(5)
            << "MovePVA waypoint " << (k + 1) << " violates joint" << (i + 1)
            << " position limit: value=" << wp.joint_pos[i] << " rad, range=["
            << limits[i].min_pos << ", " << limits[i].max_pos << "] rad";
        add_diag(
          out_diagnostics, D::STAGE_KINEMATIC_LIMIT, wp.loc, "ERR_JOINT_POS_LIMIT", oss.str());
        return false;
      }
    }
    q_nodes[k + 1] = wp.joint_pos;
  }

  if (!any_vel_or_acc_or_dt) {
    // Collapse consecutive coincident joint waypoints to prevent near-zero spline intervals.
    std::vector<std::array<double, 6>> dedup_q;
    std::vector<PVAWaypoint> dedup_wps;
    dedup_q.reserve(q_nodes.size());
    dedup_wps.reserve(pva.waypoints.size());
    dedup_q.push_back(start_q);
    for (size_t k = 0; k < M; ++k) {
      double sq = 0.0;
      for (size_t j = 0; j < 6; ++j) {
        const double diff = q_nodes[k + 1][j] - dedup_q.back()[j];
        sq += diff * diff;
      }
      if (std::sqrt(sq) >= 1e-6) {
        dedup_q.push_back(q_nodes[k + 1]);
        dedup_wps.push_back(pva.waypoints[k]);
      }
    }
    if (dedup_wps.empty()) {
      dedup_q.push_back(q_nodes.back());
      dedup_wps.push_back(pva.waypoints.back());
    }

    if (dedup_wps.size() == 1) {
      MultiAxisSCurve scurve;
      scurve.build(
        start_q, dedup_q[1], limits,
        pva.options.vel_scale, pva.options.acc_scale, pva.options.jerk_scale);
      constexpr double kMaxSCurveDurationSec = 300.0;
      if (!std::isfinite(scurve.duration()) || scurve.duration() <= 0.0 ||
          scurve.duration() > kMaxSCurveDurationSec)
      {
        add_diag(
          out_diagnostics, D::STAGE_PLANNING, dedup_wps.front().loc, "ERR_DURATION_LIMIT",
          "Computed S-curve trajectory duration=" + std::to_string(scurve.duration()) +
            " s exceeds 300 s limit");
        return false;
      }
      const size_t est_samples =
        static_cast<size_t>(std::max(1LL, std::llround(scurve.duration() * 1000.0))) + 1;
      if (est_samples > max_samples) {
        add_diag(
          out_diagnostics, D::STAGE_PLANNING, dedup_wps.front().loc, "ERR_PROGRAM_RESOURCE_LIMIT",
          "Compiled program exceeds maximum 1 kHz sample budget (" +
            std::to_string(kMaxProgramSamples1kHz) + " samples)");
        return false;
      }
      bool cancelled = false;
      sampled = scurve_samples(
        scurve, dedup_wps.front().loc, 0.0, 1.0, is_cancelled, &cancelled);
      if (cancelled) {
        add_diag(out_diagnostics, D::STAGE_PLANNING, pva.loc, "ERR_CANCELLED",
          "Motion cancelled by supervisor");
        return false;
      }
    } else {
      // Pure (P) sequence: C^3 joint spline + 3rd-order direct-transcription TOPP timing.
      const std::vector<double> knot_u = C3JointSpline::chord_length_parameters(dedup_q);
      C3JointSpline spline;
      spline.build(dedup_q, knot_u);

      // Check whether the natural cubic spline overshoots joint position limits between
      // in-bounds waypoints; if so, fall back to the hard-bounded 3rd-order JointPVASolver.
      bool spline_overshoots_limits = false;
      constexpr int kCheckPerSeg = 24;
      for (size_t seg = 0; seg + 1 < knot_u.size() && !spline_overshoots_limits; ++seg) {
        for (int s = 1; s < kCheckPerSeg; ++s) {
          const double u_chk =
            knot_u[seg] + (knot_u[seg + 1] - knot_u[seg]) * static_cast<double>(s) / kCheckPerSeg;
          Vec6 q_chk, dq_chk, ddq_chk, dddq_chk;
          spline.eval(u_chk, q_chk, dq_chk, ddq_chk, dddq_chk);
          for (size_t j = 0; j < 6; ++j) {
            if (q_chk[static_cast<int>(j)] < limits[j].min_pos ||
                q_chk[static_cast<int>(j)] > limits[j].max_pos)
            {
              spline_overshoots_limits = true;
              break;
            }
          }
          if (spline_overshoots_limits) {
            break;
          }
        }
      }

      if (spline_overshoots_limits) {
        JointPVASolver::MultiWaypointResult pva_res;
        SourceLocation pva_err_loc = pva.loc;
        std::string pva_err_code, pva_err_msg;
        if (!JointPVASolver::solve_multi_waypoint(
              start_q, dedup_wps, limits,
              pva.options.vel_scale, pva.options.acc_scale, pva.options.jerk_scale,
              pva_res, pva_err_loc, pva_err_code, pva_err_msg, is_cancelled))
        {
          const uint8_t stage =
            (pva_err_code == "ERR_JOINT_POS_LIMIT" ||
             pva_err_code == "ERR_PVA_VEL_LIMIT" ||
             pva_err_code == "ERR_PVA_ACC_LIMIT" ||
             pva_err_code == "ERR_PVA_JERK_LIMIT")
            ? D::STAGE_KINEMATIC_LIMIT
            : D::STAGE_PLANNING;
          add_diag(out_diagnostics, stage, pva_err_loc, pva_err_code, pva_err_msg);
          return false;
        }
        sampled = std::move(pva_res.trajectory);
      } else {
        if (knot_u.size() > 2) {
          spline.set_pinned_boundaries(
            std::vector<double>(knot_u.begin() + 1, knot_u.end() - 1));
        }
        std::string topp_err;
        std::vector<std::string> topp_warnings;
        TOPPSolveOptions topp_opts;
        topp_opts.is_cancelled = is_cancelled;
        if (!TOPPJerkSolver::solve(
              spline, nullptr, limits, cart_limits,
              pva.options.vel_scale, pva.options.acc_scale, pva.options.jerk_scale,
              pva.loc, sampled, topp_err, &topp_warnings, topp_opts))
        {
          const bool was_cancelled = (is_cancelled && is_cancelled());
          add_diag(
            out_diagnostics, D::STAGE_PLANNING, pva.loc,
            was_cancelled ? "ERR_CANCELLED" : "ERR_TOPP_SOLVER", topp_err);
          return false;
        }
        for (const auto & w : topp_warnings) {
          add_warning(out_diagnostics, D::STAGE_PLANNING, pva.loc, "WARN_TOPP_SUBOPTIMAL", w);
        }
        const size_t dedup_M = dedup_wps.size();
        for (auto & s : sampled.samples) {
          const auto it = std::upper_bound(knot_u.begin() + 1, knot_u.end() - 1, s.path_u);
          const size_t wp_idx = std::min(
            dedup_M - 1, static_cast<size_t>(std::distance(knot_u.begin() + 1, it)));
          s.loc = dedup_wps[wp_idx].loc;
        }
      }
    }
  } else {
    // Explicit / mixed Joint MovePVA: 6-DOF 3rd-order multi-waypoint PVA solver
    // (hard [min_pos, max_pos] clamping, exact dt, free-(v_k, a_k) optimization).
    JointPVASolver::MultiWaypointResult pva_res;
    SourceLocation pva_err_loc = pva.loc;
    std::string pva_err_code, pva_err_msg;
    if (!JointPVASolver::solve_multi_waypoint(
          start_q, pva.waypoints, limits,
          pva.options.vel_scale, pva.options.acc_scale, pva.options.jerk_scale,
          pva_res, pva_err_loc, pva_err_code, pva_err_msg, is_cancelled))
    {
      const uint8_t stage =
        (pva_err_code == "ERR_JOINT_POS_LIMIT" ||
         pva_err_code == "ERR_PVA_VEL_LIMIT" ||
         pva_err_code == "ERR_PVA_ACC_LIMIT" ||
         pva_err_code == "ERR_PVA_JERK_LIMIT")
        ? D::STAGE_KINEMATIC_LIMIT
        : D::STAGE_PLANNING;
      add_diag(out_diagnostics, stage, pva_err_loc, pva_err_code, pva_err_msg);
      return false;
    }
    sampled = std::move(pva_res.trajectory);
  }

  if (!verify_sampled_trajectory_1khz(
        sampled, /*check_singularity=*/false, out_diagnostics, is_impedance, true, is_cancelled,
        max_samples))
  {
    return false;
  }

  out_block = ExecutionBlock();
  out_block.source_kind = BlockSourceKind::MOVE_PVA;
  out_block.source_pva = pva;
  out_block.path_start_joints = start_q;
  populate_execution_block(sampled, is_impedance, imp_params, out_block);
  return true;
}

bool ProgramCompiler::compile(
  const std::string & source_code,
  const std::array<double, 6> & start_joints,
  CompiledProgram & out_program,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled) const
{
  out_program = CompiledProgram{};
  out_diagnostics.clear();

  if (is_cancelled && is_cancelled()) {
    add_diag(
      out_diagnostics, D::STAGE_PLANNING, SourceLocation{}, "ERR_CANCELLED",
      "Compilation cancelled by supervisor");
    return false;
  }

  // Stages 1 & 2: Lexical, Syntax, and Semantic Analysis
  ASTProgram ast;
  if (!DSLParser::parse(source_code, ast, out_diagnostics)) {
    return false;
  }

  // Validate initial robot joint configuration
  std::array<double, 6> curr_q{};
  if (!validate_and_clamp_start_joints(
        start_joints, ast.statements.front().loc, curr_q, out_diagnostics)) {
    return false;
  }

  out_program.source_code = source_code;
  out_program.total_statements = static_cast<uint32_t>(ast.total_leaf_statements);
  out_program.initial_joints = curr_q;
  size_t cumulative_samples = 0;

  auto append_block_checked = [&](ExecutionBlock && blk) -> bool {
    if (out_program.blocks.size() >= kMaxProgramBlocks) {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, blk.loc, "ERR_PROGRAM_RESOURCE_LIMIT",
        "Compiled program exceeds maximum block budget (" +
          std::to_string(kMaxProgramBlocks) + " blocks)");
      return false;
    }
    size_t blk_samples = 0;
    if (blk.type == ExecutionBlockType::RIGID_TRAJECTORY) {
      blk_samples = blk.rigid_trajectory.points.size();
    } else if (blk.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY) {
      blk_samples = blk.impedance_goal.points.size();
    }
    if (blk_samples > kMaxProgramSamples1kHz ||
        cumulative_samples + blk_samples > kMaxProgramSamples1kHz)
    {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, blk.loc, "ERR_PROGRAM_RESOURCE_LIMIT",
        "Compiled program exceeds maximum 1 kHz sample budget (" +
          std::to_string(kMaxProgramSamples1kHz) + " samples)");
      return false;
    }
    cumulative_samples += blk_samples;
    out_program.blocks.push_back(std::move(blk));
    return true;
  };

  // Recursive statement list compiler supporting corner-blended groups
  auto compile_stmt_list = [&](
      const std::vector<ASTStatement> & stmts,
      bool is_impedance,
      const ImpedanceParams & imp_params,
      auto & self_ref) -> bool {
    size_t i = 0;
    while (i < stmts.size()) {
      const auto & st = stmts[i];
      if (is_cancelled && is_cancelled()) {
        add_diag(
          out_diagnostics, D::STAGE_PLANNING, st.loc, "ERR_CANCELLED",
          "Compilation cancelled by supervisor");
        return false;
      }
      if (st.kind == StatementKind::MOTION) {
        const auto mtype = st.motion->type;
        const bool is_cart =
          (mtype == MotionCommandType::MOVE_L ||
           mtype == MotionCommandType::MOVE_C_THREE_POINT ||
           mtype == MotionCommandType::MOVE_C_CENTER_ANGLE);

        std::vector<MotionStatement> group;
        group.push_back(*st.motion);
        while (group.back().options.blend_radius > 1e-5 && i + 1 < stmts.size() &&
               stmts[i + 1].kind == StatementKind::MOTION) {
          const auto next_type = stmts[i + 1].motion->type;
          const bool next_cart =
            (next_type == MotionCommandType::MOVE_L ||
             next_type == MotionCommandType::MOVE_C_THREE_POINT ||
             next_type == MotionCommandType::MOVE_C_CENTER_ANGLE);
          if (next_cart != is_cart) {
            break;
          }
          ++i;
          group.push_back(*stmts[i].motion);
        }

        if (group.back().options.blend_radius > 1e-5) {
          std::string reason;
          if (i + 1 >= stmts.size()) {
            reason = is_impedance ? "end of ImpedanceCartesian block" : "end of program";
          } else {
            switch (stmts[i + 1].kind) {
              case StatementKind::MOTION:
                reason = is_cart
                  ? "next motion is in joint space (MoveJ/MoveP)"
                  : "next motion is in Cartesian space (MoveL/MoveC)";
                break;
              case StatementKind::MOVE_PVA:
                reason = "followed by MovePVA";
                break;
              case StatementKind::IMPEDANCE_BLOCK:
                reason = "followed by ImpedanceCartesian block";
                break;
              case StatementKind::GRIPPER:
                reason = "followed by Gripper command";
                break;
              case StatementKind::WAIT:
                reason = "followed by Wait command";
                break;
              case StatementKind::SET_PAYLOAD:
                reason = "followed by SetPayload command";
                break;
            }
          }
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(4)
              << "Blend radius ignored at end of motion group (" << reason
              << "): requested=" << group.back().options.blend_radius
              << " m, effective=0.0000 m";
          add_warning(
            out_diagnostics, D::STAGE_PLANNING, group.back().loc, "WARN_BLEND_IGNORED", oss.str());
        }

        ExecutionBlock blk;
        const size_t rem_samples =
          (cumulative_samples < kMaxProgramSamples1kHz) ?
          (kMaxProgramSamples1kHz - cumulative_samples) : 0;
        const bool ok = is_cart ?
          compile_cartesian_group(
            group, curr_q, is_impedance, imp_params, blk, out_diagnostics, is_cancelled,
            rem_samples) :
          compile_joint_group(group, curr_q, blk, out_diagnostics, is_cancelled, rem_samples);
        if (!ok) {
          return false;
        }
        curr_q = blk.end_joints;
        if (!append_block_checked(std::move(blk))) {
          return false;
        }
        ++i;
      } else if (st.kind == StatementKind::MOVE_PVA) {
        ExecutionBlock blk;
        const size_t rem_samples =
          (cumulative_samples < kMaxProgramSamples1kHz) ?
          (kMaxProgramSamples1kHz - cumulative_samples) : 0;
        if (!compile_pva_statement(
              *st.move_pva, curr_q, is_impedance, imp_params, blk, out_diagnostics, is_cancelled,
              rem_samples))
        {
          return false;
        }
        curr_q = blk.end_joints;
        if (!append_block_checked(std::move(blk))) {
          return false;
        }
        ++i;
      } else if (st.kind == StatementKind::IMPEDANCE_BLOCK) {
        if (!self_ref(st.body, true, *st.impedance_params, self_ref)) {
          return false;
        }
        ++i;
      } else if (st.kind == StatementKind::GRIPPER) {
        ExecutionBlock blk;
        blk.type = ExecutionBlockType::GRIPPER_CMD;
        blk.loc = st.loc;
        blk.start_joints = curr_q;
        blk.end_joints = curr_q;
        blk.gripper_cmd = *st.gripper;
        blk.duration_sec = st.gripper->wait_for_completion ? 0.6 : 0.01;
        if (!append_block_checked(std::move(blk))) {
          return false;
        }
        ++i;
      } else if (st.kind == StatementKind::WAIT) {
        ExecutionBlock blk;
        blk.type = ExecutionBlockType::WAIT_CMD;
        blk.loc = st.loc;
        blk.start_joints = curr_q;
        blk.end_joints = curr_q;
        blk.wait_cmd = *st.wait_stmt;
        blk.duration_sec = st.wait_stmt->duration_sec;
        if (!append_block_checked(std::move(blk))) {
          return false;
        }
        ++i;
      } else if (st.kind == StatementKind::SET_PAYLOAD) {
        if (!st.payload_stmt || !lite6_interfaces::valid_payload_params(
              st.payload_stmt->mass_kg, st.payload_stmt->com_tcp)) {
          add_diag(out_diagnostics, D::STAGE_SEMANTIC, st.loc, "ERR_PAYLOAD_RANGE",
            "Additional payload or TCP-frame center of mass exceeds simulation bounds");
          return false;
        }
        ExecutionBlock blk;
        blk.type = ExecutionBlockType::PAYLOAD_CMD;
        blk.loc = st.loc;
        blk.start_joints = curr_q;
        blk.end_joints = curr_q;
        blk.payload_cmd = *st.payload_stmt;
        blk.duration_sec = 0.05;
        if (!append_block_checked(std::move(blk))) {
          return false;
        }
        ++i;
      }
    }
    return true;
  };

  if (!compile_stmt_list(ast.statements, false, ImpedanceParams{}, compile_stmt_list)) {
    DSLParser::enforce_diagnostic_budget(out_diagnostics);
    return false;
  }

  out_program.total_blocks = static_cast<uint32_t>(out_program.blocks.size());
  double total_dur = 0.0;
  uint32_t total_samples = 0;
  for (const auto & blk : out_program.blocks) {
    total_dur += blk.duration_sec;
    if (blk.type == ExecutionBlockType::RIGID_TRAJECTORY) {
      total_samples += static_cast<uint32_t>(blk.rigid_trajectory.points.size());
    } else if (blk.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY) {
      total_samples += static_cast<uint32_t>(blk.impedance_goal.points.size());
    }
  }
  out_program.estimated_duration_sec = total_dur;
  out_program.total_samples_1khz = total_samples;

  const auto stamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  out_program.program_id = "prog_" + std::to_string(stamp_ms);
  DSLParser::enforce_diagnostic_budget(out_diagnostics);
  return true;
}

bool ProgramCompiler::plan_single_motion(
  const MotionStatement & motion,
  const std::array<double, 6> & start_joints,
  trajectory_msgs::msg::JointTrajectory & out_trajectory,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled) const
{
  out_trajectory = trajectory_msgs::msg::JointTrajectory{};
  out_diagnostics.clear();

  if (is_cancelled && is_cancelled()) {
    add_diag(
      out_diagnostics, D::STAGE_PLANNING, motion.loc, "ERR_CANCELLED",
      "Motion cancelled by supervisor");
    return false;
  }

  if (!std::isfinite(motion.options.vel_scale) || !std::isfinite(motion.options.acc_scale) ||
      !std::isfinite(motion.options.jerk_scale) ||
      motion.options.vel_scale < 0.01 || motion.options.vel_scale > 1.0 ||
      motion.options.acc_scale < 0.01 || motion.options.acc_scale > 1.0 ||
      motion.options.jerk_scale < 0.01 || motion.options.jerk_scale > 1.0)
  {
    add_diag(
      out_diagnostics, D::STAGE_SEMANTIC, motion.loc, "ERR_INVALID_SCALE",
      "Scaling factors must be finite and lie in [0.01, 1.0]");
    return false;
  }

  std::array<double, 6> start_q{};
  if (!validate_and_clamp_start_joints(start_joints, motion.loc, start_q, out_diagnostics)) {
    return false;
  }

  MotionStatement single = motion;
  single.options.blend_radius = 0.0;
  const std::vector<MotionStatement> group{single};

  ExecutionBlock blk;
  const bool is_cart =
    (single.type == MotionCommandType::MOVE_L ||
     single.type == MotionCommandType::MOVE_C_THREE_POINT ||
     single.type == MotionCommandType::MOVE_C_CENTER_ANGLE);

  const bool ok = is_cart ?
    compile_cartesian_group(
      group, start_q, /*is_impedance=*/false, ImpedanceParams{}, blk,
      out_diagnostics, is_cancelled) :
    compile_joint_group(group, start_q, blk, out_diagnostics, is_cancelled);
  if (!ok) {
    return false;
  }
  out_trajectory = std::move(blk.rigid_trajectory);
  return true;
}

bool ProgramCompiler::verify_joint_trajectory(
  const trajectory_msgs::msg::JointTrajectory & trajectory,
  bool check_singularity_along_path,
  bool enforce_jerk,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled) const
{
  out_diagnostics.clear();
  const SourceLocation loc{0, 0, -1, "<joint_trajectory>"};
  constexpr size_t kMaxTrajectoryPoints = 300000;
  if (trajectory.joint_names != kJointNames || trajectory.points.size() < 2) {
    add_diag(
      out_diagnostics, D::STAGE_SEMANTIC, loc, "ERR_INVALID_TRAJECTORY",
      "Invalid six-axis joint-name/order or point count");
    return false;
  }
  if (trajectory.points.size() > kMaxTrajectoryPoints) {
    add_diag(
      out_diagnostics, D::STAGE_SEMANTIC, loc, "ERR_INVALID_TRAJECTORY",
      "Trajectory exceeds point limit");
    return false;
  }

  SampledTrajectory1kHz sampled;
  sampled.samples.reserve(trajectory.points.size());
  double prev_time = -1.0;
  for (size_t k = 0; k < trajectory.points.size(); ++k) {
    if (k % 64 == 0 && is_cancelled && is_cancelled()) {
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, loc, "ERR_CANCELLED",
        "Motion cancelled by supervisor");
      return false;
    }
    const auto & p = trajectory.points[k];
    if (p.positions.size() != 6 || p.velocities.size() != 6 || p.accelerations.size() != 6) {
      add_diag(
        out_diagnostics, D::STAGE_SEMANTIC, loc, "ERR_INVALID_TRAJECTORY",
        "Incomplete joint trajectory point");
      return false;
    }
    const double t =
      static_cast<double>(p.time_from_start.sec) + 1e-9 * p.time_from_start.nanosec;
    if (!std::isfinite(t) || t <= prev_time + 1e-12) {
      add_diag(
        out_diagnostics, D::STAGE_KINEMATIC_LIMIT, loc, "ERR_NONMONOTONE_TIME",
        "Non-monotone trajectory timestamps");
      return false;
    }
    SampledTrajectory1kHz::Sample smp;
    smp.time_sec = t;
    smp.path_u = static_cast<double>(k) / static_cast<double>(trajectory.points.size() - 1);
    for (size_t i = 0; i < 6; ++i) {
      smp.q[i] = p.positions[i];
      smp.dq[i] = p.velocities[i];
      smp.ddq[i] = p.accelerations[i];
    }
    smp.loc = loc;
    sampled.samples.push_back(smp);
    prev_time = t;
  }
  sampled.duration_sec = prev_time;
  return verify_sampled_trajectory_1khz(
    sampled, check_singularity_along_path, out_diagnostics,
    /*is_impedance=*/false, enforce_jerk, is_cancelled, kMaxTrajectoryPoints);
}

bool ProgramCompiler::plan_alignment_bridge(
  const std::array<double, 6> & q_from,
  const std::array<double, 6> & q_to,
  double vel_scale,
  double acc_scale,
  trajectory_msgs::msg::JointTrajectory & out_traj,
  std::string & out_error,
  const Cancellation & is_cancelled) const
{
  if (is_cancelled && is_cancelled()) {
    out_error = "Motion cancelled by supervisor";
    return false;
  }
  const auto & limits = engine_.get_joint_limits();
  std::array<double, 6> q0 = q_from;
  std::array<double, 6> q1 = q_to;
  for (size_t i = 0; i < 6; ++i) {
    if (!std::isfinite(q0[i]) || !std::isfinite(q1[i]) ||
        q0[i] < limits[i].min_pos - lite6_kinematics::tolerance::kObservedPosition ||
        q0[i] > limits[i].max_pos + lite6_kinematics::tolerance::kObservedPosition ||
        q1[i] < limits[i].min_pos - lite6_kinematics::tolerance::kObservedPosition ||
        q1[i] > limits[i].max_pos + lite6_kinematics::tolerance::kObservedPosition) {
      out_error = "Alignment bridge endpoints exceed joint position limits";
      return false;
    }
    q0[i] = std::clamp(q0[i], limits[i].min_pos, limits[i].max_pos);
    q1[i] = std::clamp(q1[i], limits[i].min_pos, limits[i].max_pos);
  }

  MultiAxisSCurve scurve;
  scurve.build(q0, q1, limits, std::clamp(vel_scale, 0.05, 1.0), std::clamp(acc_scale, 0.05, 1.0));
  const SourceLocation bridge_loc{0, 0, -1, "<alignment_bridge>"};
  bool cancelled = false;
  const SampledTrajectory1kHz sampled = scurve_samples(
    scurve, bridge_loc, 0.0, 1.0, is_cancelled, &cancelled);
  if (cancelled) {
    out_error = "Motion cancelled by supervisor";
    return false;
  }

  std::vector<Diagnostic> diags;
  if (!verify_sampled_trajectory_1khz(sampled, false, diags, false, true, is_cancelled)) {
    out_error = first_error_message(diags, "Alignment bridge failed verification");
    return false;
  }

  ExecutionBlock blk;
  populate_execution_block(sampled, false, ImpedanceParams{}, blk);
  out_traj = std::move(blk.rigid_trajectory);
  return true;
}

ProgramCompiler::PauseSpliceStatus ProgramCompiler::plan_pause_splice(
  const ExecutionBlock & block,
  double t_switch_sec,
  trajectory_msgs::msg::JointTrajectory & out_tail,
  size_t & out_end_sample,
  std::string & out_error,
  std::vector<double> * out_source_times) const
{
  // Share of the acceleration limit used for the initial stop-duration guess, and the 1 kHz grid.
  constexpr double kLimitShare = 0.8;
  constexpr double kDt = 0.001;
  constexpr int kMaxSearch = 48;

  const auto & pts = block.rigid_trajectory.points;
  if (block.type != ExecutionBlockType::RIGID_TRAJECTORY || pts.size() < 3) {
    out_error = "Pause splice requires a rigid trajectory block";
    return PauseSpliceStatus::FAILED;
  }
  auto t_of = [](const trajectory_msgs::msg::JointTrajectoryPoint & p) {
    return p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec;
  };
  const size_t n = pts.size();
  const double t_end = t_of(pts.back());

  // Switch sample: the first original sample at or after t_switch_sec.
  size_t k_s = 0;
  {
    const auto it = std::lower_bound(
      pts.begin(), pts.end(), t_switch_sec - 1e-9,
      [&t_of](const trajectory_msgs::msg::JointTrajectoryPoint & p, double t) {
        return t_of(p) < t;
      });
    k_s = static_cast<size_t>(std::distance(pts.begin(), it));
  }
  if (k_s + 2 >= n) {
    return PauseSpliceStatus::LET_FINISH;
  }
  const double t_sw = t_of(pts[k_s]);
  const double remaining = t_end - t_sw;

  // Resolve the programmed vel/acc/jerk scales active at any sample time tau.
  auto options_at_time = [&](double tau) -> MotionOptions {
    MotionOptions full;
    full.vel_scale = 1.0;
    full.acc_scale = 1.0;
    full.jerk_scale = 1.0;
    if (block.source_kind == BlockSourceKind::MOVE_PVA) {
      return block.source_pva.options;
    }
    if ((block.source_kind == BlockSourceKind::CARTESIAN_GROUP ||
         block.source_kind == BlockSourceKind::JOINT_GROUP) &&
        !block.source_motions.empty())
    {
      const size_t idx = std::min(
        n - 1, static_cast<size_t>(std::max<long long>(0LL, std::llround(tau / kDt))));
      if (idx < block.sample_locations.size()) {
        const int stmt_idx = block.sample_locations[idx].statement_index;
        for (const auto & m : block.source_motions) {
          if (m.loc.statement_index == stmt_idx) {
            return m.options;
          }
        }
      }
      return block.source_motions.front().options;
    }
    return full;
  };

  // Original reference at block time tau: single consistent quintic Hermite polynomial
  // per 1 ms interval matching endpoint (q, dq, ddq) at both ends, ensuring
  // dq = d/dtau q and ddq = d^2/dtau^2 q identically (and exact on constant-jerk cubics).
  auto eval_orig = [&](double tau, Vec6 & q, Vec6 & dq, Vec6 & ddq) {
    tau = std::clamp(tau, 0.0, t_end);
    size_t a = std::min(n - 2, static_cast<size_t>(std::max(0.0, std::floor(tau / kDt))));
    while (a + 1 < n - 1 && t_of(pts[a + 1]) <= tau) {
      ++a;
    }
    while (a > 0 && t_of(pts[a]) > tau) {
      --a;
    }
    const auto & pa = pts[a];
    const auto & pb = pts[a + 1];
    const double h = std::max(1e-9, t_of(pb) - t_of(pa));
    const double h2 = h * h;
    const double s = std::clamp((tau - t_of(pa)) / h, 0.0, 1.0);
    const double s2 = s * s;
    const double s3 = s2 * s;
    const double s4 = s3 * s;
    const double s5 = s4 * s;
    for (int i = 0; i < 6; ++i) {
      const size_t j = static_cast<size_t>(i);
      const double q0 = pa.positions[j];
      const double v0 = pa.velocities[j];
      const double a0 = pa.accelerations[j];
      const double q1 = pb.positions[j];
      const double v1 = pb.velocities[j];
      const double a1 = pb.accelerations[j];
      const double d = q1 - q0;
      const double c0 = q0;
      const double c1 = v0 * h;
      const double c2 = 0.5 * a0 * h2;
      const double c3 = 10.0 * d - (6.0 * v0 + 4.0 * v1) * h - (1.5 * a0 - 0.5 * a1) * h2;
      const double c4 = -15.0 * d + (8.0 * v0 + 7.0 * v1) * h + (1.5 * a0 - a1) * h2;
      const double c5 = 6.0 * d - 3.0 * (v0 + v1) * h - 0.5 * (a0 - a1) * h2;
      q[i] = c0 + c1 * s + c2 * s2 + c3 * s3 + c4 * s4 + c5 * s5;
      dq[i] = (c1 + 2.0 * c2 * s + 3.0 * c3 * s2 + 4.0 * c4 * s3 + 5.0 * c5 * s4) / h;
      ddq[i] = (2.0 * c2 + 6.0 * c3 * s + 12.0 * c4 * s2 + 20.0 * c5 * s3) / h2;
    }
  };

  // sigma(x) = 1 - S7(x), S7 = 35x^4 - 84x^5 + 70x^6 - 20x^7 (C^3 smoothstep);
  // integral of S7 over [0, x] = 7x^5 - 14x^6 + 10x^7 - 2.5x^8, so the stop consumes
  // exactly T_d / 2 of block time.
  auto s7 = [](double x) {
    const double x4 = x * x * x * x;
    return x4 * (35.0 + x * (-84.0 + x * (70.0 - 20.0 * x)));
  };
  auto s7_d = [](double x) {
    const double x3 = x * x * x;
    return x3 * (140.0 + x * (-420.0 + x * (420.0 - 140.0 * x)));
  };
  auto s7_int = [](double x) {
    const double x5 = x * x * x * x * x;
    return x5 * (7.0 + x * (-14.0 + x * (10.0 - 2.5 * x)));
  };

  const auto & limits = engine_.get_joint_limits();
  const auto & cart_limits = engine_.get_cartesian_limits();
  const bool check_cart =
    (block.source_kind == BlockSourceKind::CARTESIAN_GROUP) ||
    (block.source_kind == BlockSourceKind::MOVE_PVA &&
     block.source_pva.space == SpaceType::CARTESIAN);
  const auto & model = engine_.get_pin_model();
  const auto tcp = engine_.tcp_frame_id();
  auto data = engine_.create_data_workspace();

  auto eval_cartesian_kin = [&](
    const Vec6 & q, const Vec6 & v, const Vec6 & a,
    Eigen::Vector3d & v_lin, Eigen::Vector3d & w_ang,
    Eigen::Vector3d & a_lin, Eigen::Vector3d & alpha_ang)
  {
    pinocchio::Data::Matrix6x J(6, 6), dJ(6, 6);
    J.setZero();
    dJ.setZero();
    pinocchio::computeFrameJacobian(model, data, q, tcp, pinocchio::LOCAL_WORLD_ALIGNED, J);
    pinocchio::computeJointJacobiansTimeVariation(model, data, q, v);
    pinocchio::updateFramePlacement(model, data, tcp);
    pinocchio::getFrameJacobianTimeVariation(model, data, tcp, pinocchio::LOCAL_WORLD_ALIGNED, dJ);
    const Vec6 V = J * v;
    const Vec6 A = J * a + dJ * v;
    v_lin = V.head<3>();
    w_ang = V.tail<3>();
    a_lin = A.head<3>();
    alpha_ang = A.tail<3>();
  };

  const MotionOptions opts0 = options_at_time(t_sw);
  double t_d = 0.05;
  for (size_t i = 0; i < 6; ++i) {
    // Peak sigma_dot of the septic smoothstep is 2.1875 / T_d.
    const double a_eff = std::max(1e-4, opts0.acc_scale * limits[i].max_acc);
    t_d = std::max(t_d, 2.1875 * std::abs(pts[k_s].velocities[i]) / (kLimitShare * a_eff));
  }
  if (check_cart) {
    Vec6 q0, v0, a0;
    for (int i = 0; i < 6; ++i) {
      q0[i] = pts[k_s].positions[static_cast<size_t>(i)];
      v0[i] = pts[k_s].velocities[static_cast<size_t>(i)];
      a0[i] = pts[k_s].accelerations[static_cast<size_t>(i)];
    }
    Eigen::Vector3d vl0, wa0, al0, aa0;
    eval_cartesian_kin(q0, v0, a0, vl0, wa0, al0, aa0);
    t_d = std::max({
      t_d,
      2.1875 * vl0.norm() / std::max(1e-4, kLimitShare * opts0.acc_scale * cart_limits.max_trans_acc),
      2.1875 * wa0.norm() / std::max(1e-4, kLimitShare * opts0.acc_scale * cart_limits.max_rot_acc)});
  }

  constexpr double kMaxLetFinishRemainingSec = 0.35;
  constexpr double kMaxPauseStopDurationSec = 1.2;
  for (int attempt = 0; attempt < kMaxSearch; ++attempt, t_d *= 1.12) {
    const int ticks = static_cast<int>(std::ceil(t_d / kDt - 1e-9));
    const double td = ticks * kDt;
    if (0.5 * td >= remaining - kDt || td >= remaining || td > kMaxPauseStopDurationSec) {
      if (attempt == 0 && remaining <= kMaxLetFinishRemainingSec && 0.5 * td >= remaining - kDt) {
        // Already near segment end: programmed stop finishes faster than a path-preserving ramp.
        return PauseSpliceStatus::LET_FINISH;
      }
      out_error =
        "No admissible fast path-preserving stop within limits; cancel braking required";
      return PauseSpliceStatus::FAILED;
    }
    trajectory_msgs::msg::JointTrajectory tail;
    tail.joint_names = block.rigid_trajectory.joint_names;
    tail.points.reserve(static_cast<size_t>(ticks) + 1);
    tail.points.push_back(pts[k_s]);  // verbatim: seamless controller switch
    tail.points.front().effort.clear();
    std::vector<double> source_times;
    source_times.reserve(static_cast<size_t>(ticks) + 1);
    source_times.push_back(t_sw);
    const int64_t t0_ns = static_cast<int64_t>(pts[k_s].time_from_start.sec) * 1000000000LL +
      static_cast<int64_t>(pts[k_s].time_from_start.nanosec);
    bool ok = true;
    Vec6 prev_ddq;
    for (int i = 0; i < 6; ++i) {
      prev_ddq[i] = pts[k_s].accelerations[static_cast<size_t>(i)];
    }
    double tau_end = t_sw;
    for (int k = 1; k <= ticks && ok; ++k) {
      const double x = static_cast<double>(k) / ticks;
      const double sigma = 1.0 - s7(x);
      const double sigma_dot = -s7_d(x) / td;
      const double tau = t_sw + td * (x - s7_int(x));
      Vec6 q, dq_o, ddq_o;
      eval_orig(tau, q, dq_o, ddq_o);
      const MotionOptions opts = options_at_time(tau);
      trajectory_msgs::msg::JointTrajectoryPoint p;
      p.positions.resize(6);
      p.velocities.resize(6);
      p.accelerations.resize(6);
      const int64_t t_ns = t0_ns + static_cast<int64_t>(k) * 1000000LL;
      p.time_from_start.sec = static_cast<int32_t>(t_ns / 1000000000LL);
      p.time_from_start.nanosec = static_cast<uint32_t>(t_ns % 1000000000LL);
      Vec6 v_vec = Vec6::Zero(), a_vec = Vec6::Zero();
      for (int i = 0; i < 6; ++i) {
        const size_t j = static_cast<size_t>(i);
        const bool last = (k == ticks);
        const double v = last ? 0.0 : dq_o[i] * sigma;
        const double a = last ? 0.0 : ddq_o[i] * sigma * sigma + dq_o[i] * sigma_dot;
        const auto & lim = limits[j];
        const double v_lim = lim.max_vel * opts.vel_scale;
        const double a_lim = lim.max_acc * opts.acc_scale;
        const double j_lim = lim.max_jerk * opts.jerk_scale;
        if (std::abs(v) > v_lim + lite6_kinematics::tolerance::kTrajectoryVelocity ||
            std::abs(a) > a_lim + lite6_kinematics::tolerance::kTrajectoryAcceleration ||
            std::abs(a - prev_ddq[i]) / kDt > j_lim * 1.001 + 1e-3)
        {
          ok = false;
          break;
        }
        p.positions[j] = q[i];
        p.velocities[j] = v;
        p.accelerations[j] = a;
        v_vec[i] = v;
        a_vec[i] = a;
        prev_ddq[i] = a;
      }
      if (ok && check_cart && (k % 5 == 0 || k == 1 || k == ticks)) {
        Eigen::Vector3d vl, wa, al, aa;
        eval_cartesian_kin(q, v_vec, a_vec, vl, wa, al, aa);
        if (vl.norm() > cart_limits.max_trans_vel * opts.vel_scale + 1e-4 ||
            wa.norm() > cart_limits.max_rot_vel * opts.vel_scale + 1e-4 ||
            al.norm() > cart_limits.max_trans_acc * opts.acc_scale + 1e-3 ||
            aa.norm() > cart_limits.max_rot_acc * opts.acc_scale + 1e-3)
        {
          ok = false;
        }
      }
      tau_end = tau;
      tail.points.push_back(std::move(p));
      source_times.push_back(tau);
    }
    // Full 1 kHz Cartesian confirmation on the accepted candidate.
    if (ok && check_cart) {
      for (int k = 1; k <= ticks && ok; ++k) {
        if (k % 5 == 0 || k == 1 || k == ticks) {
          continue;
        }
        const double x = static_cast<double>(k) / ticks;
        const double tau = t_sw + td * (x - s7_int(x));
        const MotionOptions opts = options_at_time(tau);
        Vec6 q_vec, v_vec, a_vec;
        for (int i = 0; i < 6; ++i) {
          q_vec[i] = tail.points[static_cast<size_t>(k)].positions[static_cast<size_t>(i)];
          v_vec[i] = tail.points[static_cast<size_t>(k)].velocities[static_cast<size_t>(i)];
          a_vec[i] = tail.points[static_cast<size_t>(k)].accelerations[static_cast<size_t>(i)];
        }
        Eigen::Vector3d vl, wa, al, aa;
        eval_cartesian_kin(q_vec, v_vec, a_vec, vl, wa, al, aa);
        if (vl.norm() > cart_limits.max_trans_vel * opts.vel_scale + 1e-4 ||
            wa.norm() > cart_limits.max_rot_vel * opts.vel_scale + 1e-4 ||
            al.norm() > cart_limits.max_trans_acc * opts.acc_scale + 1e-3 ||
            aa.norm() > cart_limits.max_rot_acc * opts.acc_scale + 1e-3)
        {
          ok = false;
        }
      }
    }
    if (!ok) {
      continue;
    }
    out_tail = std::move(tail);
    out_end_sample = std::min(n - 1, static_cast<size_t>(std::llround(tau_end / kDt)));
    if (out_source_times != nullptr) {
      *out_source_times = std::move(source_times);
    }
    return PauseSpliceStatus::OK;
  }
  out_error = "No admissible path-preserving stop within joint/Cartesian limits";
  return PauseSpliceStatus::FAILED;
}

bool ProgramCompiler::replan_remaining_block(
  const ExecutionBlock & original_block,
  size_t pause_sample_idx,
  const std::array<double, 6> & q_actual,
  ExecutionBlock & out_resumed_block,
  std::string & out_error,
  const Cancellation & is_cancelled) const
{
  auto cancelled_now = [&]() -> bool {
    if (is_cancelled && is_cancelled()) {
      out_error = "Motion cancelled by supervisor";
      return true;
    }
    return false;
  };
  if (cancelled_now()) {
    return false;
  }
  const bool is_imp = (original_block.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY);
  const size_t total_pts = is_imp ?
    original_block.impedance_goal.points.size() :
    original_block.rigid_trajectory.points.size();
  if (total_pts < 2) {
    out_error = "Original trajectory block is empty";
    return false;
  }
  auto get_pt_q = [&](size_t idx) -> std::array<double, 6> {
    std::array<double, 6> q{};
    if (is_imp) {
      q = original_block.impedance_goal.points[idx].positions;
    } else {
      for (size_t i = 0; i < 6; ++i) {
        q[i] = original_block.rigid_trajectory.points[idx].positions[i];
      }
    }
    return q;
  };
  auto path_u_at = [&](size_t idx) {
    return original_block.sample_path_u.size() == total_pts ?
      original_block.sample_path_u[idx] :
      static_cast<double>(idx) / static_cast<double>(total_pts - 1);
  };
  auto loc_at = [&](size_t idx) {
    return idx < original_block.sample_locations.size() ?
      original_block.sample_locations[idx] : original_block.loc;
  };

  // Find the reference nearest the actual stopped pose, searching forward past
  // the delayed pause sample. Stop at a close valley to preserve loop ordering.
  auto dist_sq_at = [&](size_t idx) -> double {
    const auto q = get_pt_q(idx);
    double d2 = 0.0;
    for (size_t i = 0; i < 6; ++i) {
      const double diff = q[i] - q_actual[i];
      d2 += diff * diff;
    }
    return d2;
  };

  const size_t pause_idx = std::min(pause_sample_idx, total_pts - 1);
  const size_t lo = pause_idx > 500 ? pause_idx - 500 : 0;
  const size_t primary_hi = std::min(total_pts - 1, pause_idx + 2500);
  size_t resume_idx = pause_idx;
  double best = std::numeric_limits<double>::infinity();
  for (size_t idx = lo; idx <= primary_hi; ++idx) {
    const double d2 = dist_sq_at(idx);
    if (d2 < best) {
      best = d2;
      resume_idx = idx;
    }
  }
  constexpr double kCloseMatchSq = 1e-4;  // (0.01 rad)^2
  if (primary_hi + 1 < total_pts &&
      (resume_idx + 100 >= primary_hi || best > kCloseMatchSq))
  {
    bool entered_close_valley = (best <= kCloseMatchSq);
    for (size_t idx = primary_hi + 1; idx < total_pts; ++idx) {
      const double d2 = dist_sq_at(idx);
      if (d2 < best) {
        best = d2;
        resume_idx = idx;
        if (best <= kCloseMatchSq) {
          entered_close_valley = true;
        }
      } else if (entered_close_valley && d2 > std::max(4.0 * best, 4.0 * kCloseMatchSq) &&
                 idx > resume_idx + 250)
      {
        break;
      }
    }
  }
  const double u_r = path_u_at(resume_idx);
  const SourceLocation loc_r = loc_at(resume_idx);

  // 2. Programmed options of the interrupted motion (never exceeded on resume).
  MotionOptions opts;
  opts.vel_scale = 0.3;
  opts.acc_scale = 0.3;
  if ((original_block.source_kind == BlockSourceKind::CARTESIAN_GROUP ||
       original_block.source_kind == BlockSourceKind::JOINT_GROUP) &&
      !original_block.source_motions.empty())
  {
    opts = original_block.source_motions.front().options;
    for (const auto & m : original_block.source_motions) {
      opts.vel_scale = std::min(opts.vel_scale, m.options.vel_scale);
      opts.acc_scale = std::min(opts.acc_scale, m.options.acc_scale);
      opts.jerk_scale = std::min(opts.jerk_scale, m.options.jerk_scale);
    }
  } else if (original_block.source_kind == BlockSourceKind::MOVE_PVA) {
    opts = original_block.source_pva.options;
  }
  const auto limits = motion_limits(is_imp);
  auto diag_error = [&](const std::vector<Diagnostic> & diags, const std::string & fallback) {
    out_error = first_error_message(diags, fallback);
    return false;
  };
  auto map_path_u = [u_r](SampledTrajectory1kHz & traj) {
    for (auto & smp : traj.samples) {
      smp.path_u = u_r + smp.path_u * (1.0 - u_r);
    }
  };

  // 3. Remaining geometric path from u_r, re-parameterized with the programmed options.
  SampledTrajectory1kHz rest;
  const bool has_cartesian_path = static_cast<bool>(original_block.cartesian_path);
  bool check_singularity = has_cartesian_path;
  bool straight_to_end = has_cartesian_path ? u_r >= 1.0 : (total_pts - 1 - resume_idx) <= 5;
  if (!straight_to_end) {
    if (cancelled_now()) {
      return false;
    }
    std::vector<Diagnostic> diags;
    if (has_cartesian_path) {
      const RestrictedCartesianPath sub(original_block.cartesian_path, u_r);
      if (!plan_cartesian_path(
            sub, get_pt_q(resume_idx), opts, loc_r, is_imp, rest, diags, is_cancelled))
      {
        return diag_error(diags, "Resumed Cartesian path planning failed");
      }
      map_path_u(rest);
    } else {
      switch (original_block.source_kind) {
        case BlockSourceKind::CARTESIAN_GROUP:
          out_error = "Cartesian block has no retained path for resume";
          return false;
        case BlockSourceKind::JOINT_GROUP: {
          if (original_block.source_motions.size() < 2) {
            // A single PTP motion stays a straight joint line to its target.
            straight_to_end = true;
            break;
          }
          std::vector<std::array<double, 6>> waypoints;
          JointCompositePath full;
          if (!build_joint_group_path(
                original_block.source_motions, original_block.path_start_joints,
                waypoints, full, diags, is_cancelled))
          {
            return diag_error(diags, "Cannot rebuild joint path for resume");
          }
          if (waypoints.size() <= 2 || full.empty()) {
            // Zero-length motions collapsed the group to a single segment with no blends:
            // resume directly along the straight joint line to the block target.
            straight_to_end = true;
            break;
          }
          const JointCompositePath sub = full.restricted(u_r);
          std::string topp_err;
          TOPPSolveOptions topp_opts;
          topp_opts.is_cancelled = is_cancelled;
          if (!TOPPJerkSolver::solve(
                sub, nullptr, limits, engine_.get_cartesian_limits(),
                opts.vel_scale, opts.acc_scale, opts.jerk_scale, loc_r, rest, topp_err,
                nullptr, topp_opts))
          {
            out_error = "Resumed joint path planning failed: " + topp_err;
            return false;
          }
          map_path_u(rest);
          break;
        }
        default: {
          // Re-time the remaining joint geometry at the programmed scales.
          // Space knots by arc length to avoid clustering during deceleration.
          std::vector<double> arc(total_pts, 0.0);
          for (size_t idx = resume_idx + 1; idx < total_pts; ++idx) {
            const auto qa = get_pt_q(idx - 1);
            const auto qb = get_pt_q(idx);
            double d2 = 0.0;
            for (size_t i = 0; i < 6; ++i) {
              d2 += (qb[i] - qa[i]) * (qb[i] - qa[i]);
            }
            arc[idx] = arc[idx - 1] + std::sqrt(d2);
          }
          const double total_arc = arc[total_pts - 1];
          const double spacing = std::max(total_arc / 60.0, 0.01);
          std::vector<std::array<double, 6>> knots{get_pt_q(resume_idx)};
          std::vector<size_t> knot_idx{resume_idx};
          for (size_t idx = resume_idx + 1; idx + 1 < total_pts; ++idx) {
            if (arc[idx] - arc[knot_idx.back()] >= spacing &&
                total_arc - arc[idx] >= 0.5 * spacing)
            {
              knots.push_back(get_pt_q(idx));
              knot_idx.push_back(idx);
            }
          }
          knots.push_back(original_block.end_joints);
          knot_idx.push_back(total_pts - 1);
          C3JointSpline spline;
          spline.build(knots);
          std::string topp_err;
          TOPPSolveOptions topp_opts;
          topp_opts.is_cancelled = is_cancelled;
          if (!TOPPJerkSolver::solve(
                spline, nullptr, limits, engine_.get_cartesian_limits(),
                opts.vel_scale, opts.acc_scale, opts.jerk_scale, loc_r, rest, topp_err,
                nullptr, topp_opts))
          {
            out_error = "Resumed trajectory planning failed: " + topp_err;
            return false;
          }
          const std::vector<double> knot_u = C3JointSpline::chord_length_parameters(knots);
          for (auto & smp : rest.samples) {
            const auto it = std::upper_bound(knot_u.begin() + 1, knot_u.end() - 1, smp.path_u);
            const size_t k = static_cast<size_t>(std::distance(knot_u.begin() + 1, it));
            const double span = knot_u[k + 1] - knot_u[k];
            const double frac = span > 1e-12 ? std::clamp((smp.path_u - knot_u[k]) / span, 0.0, 1.0) : 0.0;
            const size_t idx = knot_idx[k] + static_cast<size_t>(std::llround(
              frac * static_cast<double>(knot_idx[k + 1] - knot_idx[k])));
            smp.path_u = path_u_at(idx);
            smp.loc = loc_at(idx);
          }
          break;
        }
      }
    }

  }

  if (cancelled_now()) {
    return false;
  }

  // 4. Rejoin: rest-to-rest straight joint motion from the actual configuration.
  SampledTrajectory1kHz combined;
  const std::array<double, 6> join_q =
    straight_to_end ? original_block.end_joints : rest.samples.front().q;
  double join_dist = 0.0;
  for (size_t i = 0; i < 6; ++i) {
    join_dist = std::max(join_dist, std::abs(join_q[i] - q_actual[i]));
  }
  if (straight_to_end || join_dist > 1e-5) {
    // A pure correction never runs faster than 30 % nor faster than the programmed motion;
    // the remaining stroke of a single PTP motion keeps its programmed scales.
    const bool full_motion = straight_to_end && (total_pts - 1 - resume_idx) > 5;
    const double vs = full_motion ? opts.vel_scale : std::min(opts.vel_scale, 0.3);
    const double as = full_motion ? opts.acc_scale : std::min(opts.acc_scale, 0.3);
    std::array<double, 6> q_from = q_actual;
    for (size_t i = 0; i < 6; ++i) {
      if (q_from[i] < limits[i].min_pos - lite6_kinematics::tolerance::kObservedPosition ||
          q_from[i] > limits[i].max_pos + lite6_kinematics::tolerance::kObservedPosition)
      {
        out_error = "Actual configuration is outside joint limits; cannot resume";
        return false;
      }
      q_from[i] = std::clamp(q_from[i], limits[i].min_pos, limits[i].max_pos);
    }
    MultiAxisSCurve scurve;
    scurve.build(q_from, join_q, limits, vs, as, opts.jerk_scale);
    bool cancelled = false;
    combined = scurve_samples(
      scurve, loc_r, u_r, straight_to_end ? 1.0 : u_r, is_cancelled, &cancelled);
    if (cancelled) {
      out_error = "Motion cancelled by supervisor";
      return false;
    }
  }
  if (!straight_to_end) {
    append_at_rest(combined, rest);
  }

  std::vector<Diagnostic> diags;
  if (!verify_sampled_trajectory_1khz(
        combined, check_singularity, diags, is_imp, true, is_cancelled))
  {
    return diag_error(diags, "Resumed trajectory failed verification");
  }

  populate_execution_block(
    combined, is_imp, original_block.impedance_params, out_resumed_block);
  out_resumed_block.source_kind = original_block.source_kind;
  out_resumed_block.source_motions = original_block.source_motions;
  out_resumed_block.source_pva = original_block.source_pva;
  out_resumed_block.cartesian_path = original_block.cartesian_path;
  out_resumed_block.path_start_joints = original_block.path_start_joints;
  return true;
}

bool ProgramCompiler::replan_block_from_start(
  const ExecutionBlock & original_block,
  const std::array<double, 6> & q_actual,
  ExecutionBlock & out_replanned_block,
  std::vector<Diagnostic> & out_diagnostics,
  const Cancellation & is_cancelled) const
{
  out_diagnostics.clear();
  if (is_cancelled && is_cancelled()) {
    add_diag(
      out_diagnostics, D::STAGE_PLANNING, original_block.loc, "ERR_CANCELLED",
      "Motion cancelled by supervisor");
    return false;
  }
  std::array<double, 6> start_q{};
  if (!validate_and_clamp_start_joints(q_actual, original_block.loc, start_q, out_diagnostics)) {
    return false;
  }

  const bool is_imp = (original_block.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY);
  switch (original_block.source_kind) {
    case BlockSourceKind::CARTESIAN_GROUP:
      return compile_cartesian_group(
        original_block.source_motions, start_q, is_imp, original_block.impedance_params,
        out_replanned_block, out_diagnostics, is_cancelled);
    case BlockSourceKind::JOINT_GROUP:
      return compile_joint_group(
        original_block.source_motions, start_q, out_replanned_block, out_diagnostics, is_cancelled);
    case BlockSourceKind::MOVE_PVA:
      return compile_pva_statement(
        original_block.source_pva, start_q, is_imp, original_block.impedance_params,
        out_replanned_block, out_diagnostics, is_cancelled);
    case BlockSourceKind::NONE:
    default:
      add_diag(
        out_diagnostics, D::STAGE_PLANNING, original_block.loc, "ERR_NO_REPLAN_SOURCE",
        "Execution block does not have source AST primitives for start-pose replanning");
      return false;
  }
}

}  // namespace lite6_studio_planner

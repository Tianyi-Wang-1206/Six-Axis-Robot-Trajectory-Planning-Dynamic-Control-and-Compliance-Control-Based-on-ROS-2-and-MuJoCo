#include "lite6_studio_planner/execution_tracking.hpp"

#include "lite6_interfaces/srv/splice_joint_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace lite6_studio_planner
{
namespace
{

size_t trajectory_samples(const ExecutionBlock & blk)
{
  return blk.type == ExecutionBlockType::IMPEDANCE_TRAJECTORY ?
    blk.impedance_goal.points.size() : blk.rigid_trajectory.points.size();
}

// Path parameter at a fractional sample; without per-sample parameters a block's samples are
// uniform in u, matching ProgramCompiler::replan_remaining_block.
double path_u_at_sample(const ExecutionBlock & blk, double sample)
{
  const size_t n = trajectory_samples(blk);
  if (n < 2) {
    return 1.0;
  }
  const double s = std::clamp(sample, 0.0, static_cast<double>(n - 1));
  if (blk.sample_path_u.size() != n) {
    return s / static_cast<double>(n - 1);
  }
  const size_t i = std::min(n - 2, static_cast<size_t>(s));
  const double f = s - static_cast<double>(i);
  return blk.sample_path_u[i] + f * (blk.sample_path_u[i + 1] - blk.sample_path_u[i]);
}

}  // namespace

BlockProgressMap::BlockProgressMap(std::shared_ptr<const ExecutionBlock> base)
: base_(std::move(base))
{
  if (!base_) {
    return;
  }
  base_samples_ = trajectory_samples(*base_);
  if (base_samples_ >= 2 && base_->sample_path_u.size() == base_samples_) {
    monotone_u_.resize(base_samples_);
    double running = -std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < base_samples_; ++i) {
      const double u = base_->sample_path_u[i];
      running = std::isfinite(u) ? std::max(running, u) : running;
      monotone_u_[i] = running;
    }
  }
}

double BlockProgressMap::at_path_u(double u) const
{
  if (base_samples_ < 2) {
    return 1.0;
  }
  if (!std::isfinite(u)) {
    return 0.0;
  }
  if (monotone_u_.empty()) {
    return std::clamp(u, 0.0, 1.0);
  }
  if (u <= monotone_u_.front()) {
    return 0.0;
  }
  const auto it = std::lower_bound(monotone_u_.begin(), monotone_u_.end(), u);
  if (it == monotone_u_.end()) {
    return 1.0;
  }
  const size_t i = static_cast<size_t>(std::distance(monotone_u_.begin(), it));
  // monotone_u_[i - 1] < u <= monotone_u_[i]: interpolate the first crossing of u.
  const double lo = monotone_u_[i - 1];
  const double hi = monotone_u_[i];
  const double f = hi > lo ? (u - lo) / (hi - lo) : 1.0;
  return std::clamp(
    (static_cast<double>(i - 1) + f) / static_cast<double>(base_samples_ - 1), 0.0, 1.0);
}

double BlockProgressMap::at_sample(const ExecutionBlock & executing, double sample) const
{
  if (!std::isfinite(sample)) {
    return 0.0;
  }
  if (base_ && &executing == base_.get()) {
    if (base_samples_ < 2) {
      return 1.0;
    }
    return std::clamp(sample / static_cast<double>(base_samples_ - 1), 0.0, 1.0);
  }
  return at_path_u(path_u_at_sample(executing, sample));
}

double stop_tail_source_time(const std::vector<double> & source_times, double t_switch, double t)
{
  if (source_times.empty() || !(t > t_switch)) {
    return t;
  }
  const double k = (t - t_switch) * 1000.0;
  const size_t last = source_times.size() - 1;
  if (k >= static_cast<double>(last)) {
    return source_times.back();
  }
  const size_t i = static_cast<size_t>(k);
  const double f = k - static_cast<double>(i);
  return source_times[i] + f * (source_times[i + 1] - source_times[i]);
}

PauseSpliceOutcome resolve_pause_splice_outcome(
  const std::optional<SpliceServiceReply> & reply,
  const std::optional<FinishedRigidGoal> & finished,
  const std::array<uint8_t, 16> & parent_goal_id,
  const builtin_interfaces::msg::Duration & switch_time)
{
  using Resp = lite6_interfaces::srv::SpliceJointTrajectory::Response;
  std::optional<bool> from_reply;
  if (reply && reply->result_code != Resp::RESULT_NONE &&
      reply->result_code != Resp::RESULT_OUTCOME_UNKNOWN)
  {
    const bool adopted_code = reply->result_code == Resp::RESULT_ADOPTED;
    if (reply->adopted != adopted_code) {
      return PauseSpliceOutcome::UNRESOLVED;
    }
    from_reply = adopted_code;
  }
  std::optional<bool> from_status;
  if (finished && finished->goal_id == parent_goal_id) {
    if (!finished->on_splice_tail) {
      from_status = false;
    } else if (finished->splice_switch_time == switch_time) {
      from_status = true;
    } else {
      return PauseSpliceOutcome::UNRESOLVED;  // a different tail finished this goal
    }
  }
  if (from_reply && from_status && *from_reply != *from_status) {
    return PauseSpliceOutcome::UNRESOLVED;
  }
  const std::optional<bool> adopted = from_reply ? from_reply : from_status;
  if (!adopted) {
    return PauseSpliceOutcome::UNRESOLVED;
  }
  return *adopted ? PauseSpliceOutcome::ADOPTED : PauseSpliceOutcome::NOT_ADOPTED;
}

}  // namespace lite6_studio_planner

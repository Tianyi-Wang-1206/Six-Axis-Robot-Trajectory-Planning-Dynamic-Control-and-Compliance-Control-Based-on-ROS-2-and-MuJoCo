#ifndef LITE6_STUDIO_PLANNER__EXECUTION_TRACKING_HPP_
#define LITE6_STUDIO_PLANNER__EXECUTION_TRACKING_HPP_

#include "lite6_studio_planner/program_compiler.hpp"

#include <builtin_interfaces/msg/duration.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace lite6_studio_planner
{

// Block progress is a fraction of the block's base timeline: the compiled block, or its full
// replan before dispatch. A mid-block resume dispatches a remainder replanned along the base
// path, and a path-preserving pause dispatches a retimed stop tail; the elapsed time of either
// is not base progress, so both are mapped back through the path parameter.
class BlockProgressMap
{
public:
  BlockProgressMap() = default;
  explicit BlockProgressMap(std::shared_ptr<const ExecutionBlock> base);

  const std::shared_ptr<const ExecutionBlock> & base() const {return base_;}

  // Fraction [0, 1] of the base timeline at which the base path first reaches parameter u.
  double at_path_u(double u) const;

  // Base progress at fractional sample `sample` of `executing`, which must be the base block
  // object itself or a remainder replanned along the base path (sample_path_u in base terms).
  double at_sample(const ExecutionBlock & executing, double sample) const;

private:
  std::shared_ptr<const ExecutionBlock> base_;
  size_t base_samples_ = 0;
  std::vector<double> monotone_u_;  // running maximum of the base sample_path_u
};

// Block time reproduced at parent-timeline time t by a stop tail that starts at t_switch,
// where source_times[k] is the block time reproduced by tail sample k (1 kHz).
double stop_tail_source_time(const std::vector<double> & source_times, double t_switch, double t);

// Outcome of a pause splice whose adoption was not confirmed before the parent goal finished.
enum class PauseSpliceOutcome
{
  ADOPTED,      // the goal finished on the stop tail: pause mid-block at the tail end
  NOT_ADOPTED,  // the goal finished its original trajectory: the block is complete
  UNRESOLVED    // no explicit correlated evidence, or contradictory evidence
};

struct SpliceServiceReply
{
  bool adopted = false;
  uint8_t result_code = 0;
};

// ControllerStatus record of the most recently finished rigid goal.
struct FinishedRigidGoal
{
  std::array<uint8_t, 16> goal_id{};
  bool on_splice_tail = false;
  builtin_interfaces::msg::Duration splice_switch_time;
};

// Decides only from explicit controller outcomes correlated with this goal and request: the
// splice service reply (unless it reports an unknown outcome) and the finished-goal record.
// Poses are never consulted because a path can revisit its final pose mid-block.
PauseSpliceOutcome resolve_pause_splice_outcome(
  const std::optional<SpliceServiceReply> & reply,
  const std::optional<FinishedRigidGoal> & finished,
  const std::array<uint8_t, 16> & parent_goal_id,
  const builtin_interfaces::msg::Duration & switch_time);

}  // namespace lite6_studio_planner

#endif  // LITE6_STUDIO_PLANNER__EXECUTION_TRACKING_HPP_

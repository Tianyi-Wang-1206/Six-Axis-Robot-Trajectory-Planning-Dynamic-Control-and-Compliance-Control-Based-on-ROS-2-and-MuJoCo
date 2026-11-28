#include <gtest/gtest.h>

#include "lite6_interfaces/msg/controller_status.hpp"
#include "lite6_interfaces/msg/gripper_state.hpp"
#include "lite6_interfaces/msg/studio_state.hpp"
#include "lite6_interfaces/shm_registers.hpp"
#include "lite6_interfaces/srv/studio_command.hpp"
#include "lite6_studio_planner/studio_supervisor.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <thread>

namespace
{

using lite6_studio_planner::StudioSupervisor;
using S = lite6_interfaces::msg::StudioState;
using C = lite6_interfaces::srv::StudioCommand;
using CS = lite6_interfaces::msg::ControllerStatus;
using GS = lite6_interfaces::msg::GripperState;

CS make_ctrl(
  uint8_t mode,
  uint64_t epoch,
  uint64_t seq,
  uint8_t estop_reason = CS::ESTOP_NONE,
  uint64_t mode_epoch = 1)
{
  CS s;
  s.mode = mode;
  s.controller_epoch = epoch;
  s.status_seq = seq;
  s.mode_epoch = mode_epoch;
  s.estop_reason = estop_reason;
  return s;
}

// Resilient deadline-driven pump that always refreshes controller & joint observations
// cleanly before evaluating pred (never sleeping past freshness timeouts).
bool pump_studio_until(
  StudioSupervisor & sup,
  uint8_t ctrl_mode,
  uint64_t ctrl_epoch,
  uint64_t & seq,
  uint64_t mode_epoch,
  const std::function<bool(const StudioSupervisor::Snapshot &, const StudioSupervisor::Effects &)> & pred,
  uint8_t estop_reason = CS::ESTOP_NONE,
  int timeout_ms = 2000)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    sup.observe_controller(make_ctrl(ctrl_mode, ctrl_epoch, seq++, estop_reason, mode_epoch));
    auto fx_j = sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
    auto fx_w = sup.watchdog();
    StudioSupervisor::Effects combined = fx_j;
    combined.wake_worker = fx_j.wake_worker || fx_w.wake_worker;
    combined.send_estop_cmd = fx_j.send_estop_cmd || fx_w.send_estop_cmd;
    combined.cancel_controller_goals = fx_j.cancel_controller_goals || fx_w.cancel_controller_goals;
    if (pred(sup.snapshot(), combined)) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}

// ---------------------------------------------------------------------------
// 1. Full Execution Lifecycle: Boot, Compile-In-Flight Lock, Dry-Run, Run,
//    Real STATE_STOPPING, Pause, Resume, Step (Mid + End), Clear & Gripper
// ---------------------------------------------------------------------------
TEST(StudioSupervisorTest, FullLifecycleCompileLockStopPauseResumeStepAndClear)
{
  int notifications = 0;
  StudioSupervisor sup([&](const StudioSupervisor::Snapshot &) { ++notifications; });
  EXPECT_EQ(sup.snapshot().state, S::STATE_BOOT_INIT);

  uint64_t seq = 1;
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1000, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_EQ(sup.snapshot().state, S::STATE_IDLE);

  // Gripper state observation mirrors cleanly into snapshot.
  sup.observe_gripper(GS::GRASPED, true);
  EXPECT_EQ(sup.snapshot().gripper_state, GS::GRASPED);
  EXPECT_TRUE(sup.snapshot().gripper_ready);

  // RUN without a compiled program must fail.
  EXPECT_FALSE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);

  // Compile & load a program -> STATE_COMPILED_READY.
  std::string why;
  ASSERT_TRUE(sup.begin_compile(true, why));
  sup.on_compile_succeeded("prog_1", 5, 1, 10);
  sup.end_compile(true);
  ASSERT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);
  EXPECT_EQ(sup.snapshot().total_blocks, 5);
  EXPECT_EQ(sup.snapshot().program_revision, 1ULL);
  EXPECT_EQ(sup.snapshot().last_compile_request_id, 10ULL);

  // Real compile_in_flight_ lock test: starting an auto-load compile FROM STATE_COMPILED_READY
  // MUST reject CMD_RUN, CMD_STEP, and CMD_CLEAR_PROGRAM with "Compilation is currently in progress"!
  ASSERT_TRUE(sup.begin_compile(true, why));
  for (uint8_t cmd : {C::Request::CMD_RUN, C::Request::CMD_STEP, C::Request::CMD_CLEAR_PROGRAM}) {
    auto r = sup.handle_command(cmd, 0, 0, "");
    EXPECT_FALSE(r.accepted);
    EXPECT_NE(r.message.find("Compilation is currently in progress"), std::string::npos);
  }
  sup.end_compile(true);

  // Dry-run compile (auto_load = false) MUST NOT block CMD_RUN and updates last_compile_request_id!
  ASSERT_TRUE(sup.begin_compile(false, why));
  sup.on_compile_dry_run(11);
  EXPECT_EQ(sup.snapshot().last_compile_request_id, 11ULL);
  EXPECT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);
  sup.end_compile(false);

  // Optimistic epoch & revision guard rejection + matching acceptance.
  const auto snap_ready = sup.snapshot();
  EXPECT_FALSE(sup.handle_command(C::Request::CMD_RUN, sup.planner_epoch() + 1, 0, "").accepted);
  EXPECT_FALSE(sup.handle_command(C::Request::CMD_RUN, sup.planner_epoch(), snap_ready.revision + 9, "").accepted);

  auto run_res = sup.handle_command(C::Request::CMD_RUN, sup.planner_epoch(), snap_ready.revision, "");
  ASSERT_TRUE(run_res.accepted);
  EXPECT_TRUE(run_res.effects.wake_worker);
  ASSERT_EQ(sup.snapshot().state, S::STATE_RUNNING);
  const uint64_t run_sess = sup.active_session();

  // Auto-load compile is forbidden while RUNNING.
  EXPECT_FALSE(sup.begin_compile(true, why));

  // Real STATE_STOPPING transition: CMD_STOP while RUNNING -> STATE_STOPPING + cancel_controller_goals ->
  // on_stop_completed() -> STATE_COMPILED_READY!
  auto stop_running = sup.handle_command(C::Request::CMD_STOP, 0, 0, "");
  ASSERT_TRUE(stop_running.accepted);
  EXPECT_EQ(sup.snapshot().state, S::STATE_STOPPING);
  EXPECT_TRUE(stop_running.effects.cancel_controller_goals);
  EXPECT_TRUE(stop_running.effects.wake_worker);
  EXPECT_TRUE(sup.stop_requested(run_sess));
  sup.on_stop_completed(run_sess);
  ASSERT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);

  // Re-run -> PAUSE + duplicate PAUSE rejected + note_pause_deferred + on_pause_settled -> STATE_PAUSED.
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1000, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const uint64_t run_sess2 = sup.active_session();

  auto pause_res = sup.handle_command(C::Request::CMD_PAUSE, 0, 0, "");
  ASSERT_TRUE(pause_res.accepted);
  EXPECT_TRUE(sup.pause_requested(run_sess2));
  EXPECT_FALSE(sup.handle_command(C::Request::CMD_PAUSE, 0, 0, "").accepted);
  sup.note_pause_deferred("Waiting for gripper CLOSE", 2.0);
  EXPECT_NE(sup.snapshot().detail.find("gripper CLOSE"), std::string::npos);

  sup.on_pause_settled(run_sess2, 12, 3, 1, 45.0, 25.0);
  ASSERT_EQ(sup.snapshot().state, S::STATE_PAUSED);
  EXPECT_EQ(sup.snapshot().current_block_index, 1);

  // CMD_RUN rejected while PAUSED; CMD_RESUME succeeds and completes back to COMPILED_READY.
  EXPECT_FALSE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1000, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RESUME, 0, 0, "").accepted);
  ASSERT_EQ(sup.snapshot().state, S::STATE_RUNNING);
  sup.on_program_completed(sup.active_session());
  EXPECT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);

  // STEP executes single block -> pauses before next block -> final STEP reaches end (more=false)!
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1000, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  auto step_res = sup.handle_command(C::Request::CMD_STEP, 0, 0, "");
  ASSERT_TRUE(step_res.accepted);
  EXPECT_EQ(sup.snapshot().state, S::STATE_STEPPING);
  EXPECT_TRUE(sup.is_step_mode(sup.active_session()));
  sup.on_step_block_done(sup.active_session(), true, 1, 20, 4, 20.0);
  EXPECT_EQ(sup.snapshot().state, S::STATE_PAUSED);
  EXPECT_EQ(sup.snapshot().current_block_index, 1);

  // STEP from PAUSED finishing the last block (more_blocks_remaining == false) -> COMPILED_READY at 100%.
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1000, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_STEP, 0, 0, "").accepted);
  sup.on_step_block_done(sup.active_session(), false, 5, 40, 8, 100.0);
  EXPECT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);
  EXPECT_DOUBLE_EQ(sup.snapshot().total_progress_percent, 100.0);

  // CMD_CLEAR_PROGRAM clears loaded program cleanly -> STATE_IDLE.
  auto clear_res = sup.handle_command(C::Request::CMD_CLEAR_PROGRAM, 0, 0, "");
  ASSERT_TRUE(clear_res.accepted);
  EXPECT_EQ(sup.snapshot().state, S::STATE_IDLE);
  EXPECT_TRUE(sup.snapshot().loaded_program_id.empty());
  EXPECT_EQ(sup.snapshot().program_revision, 0ULL);

  // Re-load and verify on_compile_failed clears loaded program back to IDLE.
  sup.on_compile_succeeded("prog_tmp", 2, 2, 12);
  ASSERT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);
  sup.on_compile_failed(13);
  EXPECT_EQ(sup.snapshot().state, S::STATE_IDLE);
  EXPECT_TRUE(sup.snapshot().loaded_program_id.empty());
  EXPECT_GT(notifications, 10);
}

// ---------------------------------------------------------------------------
// 2. STATE_FAULT, Sync & Async CMD_RESET_FAULT, Unexpected Controller Modes,
//    on_execution_fault Stopping Race & Non-Finite Joint Observation E-STOP
// ---------------------------------------------------------------------------
TEST(StudioSupervisorTest, FaultLifecycleAsyncResetUnexpectedModesAndInvalidJoints)
{
  StudioSupervisor sup;
  uint64_t seq = 1;
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1500, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  sup.on_compile_succeeded("prog_fault", 3, 1, 1);

  // A) Non-ESTOP execution fault -> STATE_FAULT -> sync CMD_RESET_FAULT in MODE_NORMAL -> COMPILED_READY.
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const uint64_t s1 = sup.active_session();
  StudioSupervisor::Effects fx;
  sup.on_execution_fault(s1, -22, "Gripper timed out", false, fx);
  EXPECT_FALSE(fx.send_estop_cmd);
  EXPECT_EQ(sup.snapshot().state, S::STATE_FAULT);
  EXPECT_EQ(sup.snapshot().last_error_code, -22);

  // Compile succeeding while in STATE_FAULT updates program metadata while preserving STATE_FAULT!
  sup.on_compile_succeeded("prog_fault_v2", 4, 2, 2);
  EXPECT_EQ(sup.snapshot().state, S::STATE_FAULT);
  EXPECT_EQ(sup.snapshot().loaded_program_id, "prog_fault_v2");

  // Sync CMD_RESET_FAULT in MODE_NORMAL restores STATE_COMPILED_READY.
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1500, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  auto rst_sync = sup.handle_command(C::Request::CMD_RESET_FAULT, 0, 0, "");
  ASSERT_TRUE(rst_sync.accepted);
  EXPECT_FALSE(rst_sync.effects.send_enter_normal_cmd);
  EXPECT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);

  // B) Unexpected compliance mode in STATE_PAUSED -> STATE_FAULT (-10) ->
  //    async CMD_RESET_FAULT requests send_enter_normal_cmd and clears automatically on MODE_NORMAL!
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const uint64_t s2 = sup.active_session();
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_PAUSE, 0, 0, "").accepted);
  sup.on_pause_settled(s2, 5, 1, 0, 50.0, 20.0);
  ASSERT_EQ(sup.snapshot().state, S::STATE_PAUSED);

  sup.observe_controller(make_ctrl(CS::MODE_CARTESIAN_IMPEDANCE, 1500, seq++));
  EXPECT_EQ(sup.snapshot().state, S::STATE_FAULT);
  EXPECT_EQ(sup.snapshot().last_error_code, -10);

  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  auto rst_async = sup.handle_command(C::Request::CMD_RESET_FAULT, 0, 0, "");
  ASSERT_TRUE(rst_async.accepted);
  EXPECT_TRUE(rst_async.effects.send_enter_normal_cmd);
  EXPECT_EQ(rst_async.effects.controller_epoch, 1500ULL);
  EXPECT_EQ(sup.snapshot().state, S::STATE_FAULT);  // waiting for controller MODE_NORMAL

  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1500, seq++));
  EXPECT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);

  // C) on_execution_fault race with STATE_STOPPING:
  //    (1) transient block error (non -38) while controller is MODE_NORMAL completes stop cleanly;
  //    (2) error_code == -38 (failed return to MODE_NORMAL) enters STATE_FAULT.
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const uint64_t s3 = sup.active_session();
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_STOP, 0, 0, "").accepted);
  ASSERT_EQ(sup.snapshot().state, S::STATE_STOPPING);
  StudioSupervisor::Effects fx_race;
  sup.on_execution_fault(s3, -5, "transient block cancel during stop", false, fx_race);
  EXPECT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);

  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const uint64_t s3b = sup.active_session();
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_STOP, 0, 0, "").accepted);
  ASSERT_EQ(sup.snapshot().state, S::STATE_STOPPING);
  StudioSupervisor::Effects fx_race38;
  sup.on_execution_fault(s3b, -38, "failed returning controller to NORMAL", false, fx_race38);
  EXPECT_EQ(sup.snapshot().state, S::STATE_FAULT);
  EXPECT_EQ(sup.snapshot().last_error_code, -38);
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RESET_FAULT, 0, 0, "").accepted);
  ASSERT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);

  // D) Unexpected MODE_SYSID during STATE_RUNNING latches STATE_ESTOP.
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 1500, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  auto fx_sysid = sup.observe_controller(make_ctrl(CS::MODE_SYSID, 1500, seq++));
  EXPECT_TRUE(fx_sysid.send_estop_cmd);
  EXPECT_TRUE(fx_sysid.cancel_controller_goals);
  EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);

  // E) Non-finite observe_joint_state during STATE_RUNNING latches ESTOP_INVALID_STATE.
  {
    StudioSupervisor sup2;
    uint64_t seq2 = 1;
    sup2.observe_controller(make_ctrl(CS::MODE_NORMAL, 1600, seq2++));
    sup2.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
    sup2.on_compile_succeeded("p", 1, 1, 1);
    ASSERT_TRUE(sup2.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
    auto fx_nan = sup2.observe_joint_state(
      true, std::numeric_limits<double>::quiet_NaN(), true, lite6_interfaces::shm::steady_now_ns());
    EXPECT_TRUE(fx_nan.send_estop_cmd);
    EXPECT_EQ(sup2.snapshot().state, S::STATE_ESTOP);
    EXPECT_EQ(sup2.snapshot().estop_reason, CS::ESTOP_INVALID_STATE);
  }
}

// ---------------------------------------------------------------------------
// 3. Mid-Op Epoch Change, mode_epoch Recovery Abort, POST_SETTLE Re-Fault,
//    on_recovery_failed, Full Recovery & Both Joint/Controller Watchdogs
// ---------------------------------------------------------------------------
TEST(StudioSupervisorTest, EpochChangeModeEpochRecoveryAbortAndWatchdogs)
{
  StudioSupervisor sup;
  uint64_t seq = 1;
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 2000, seq++));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  sup.on_compile_succeeded("prog_2", 3, 1, 1);
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  ASSERT_EQ(sup.snapshot().state, S::STATE_RUNNING);

  // Controller reactivates mid-run in MODE_ESTOP with new epoch -> latches ESTOP immediately.
  auto fx_epoch = sup.observe_controller(
    make_ctrl(CS::MODE_ESTOP, 2001, 1, CS::ESTOP_TRAJECTORY_PATH_VELOCITY, 1));
  EXPECT_TRUE(fx_epoch.cancel_controller_goals);
  EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);
  EXPECT_TRUE(sup.snapshot().estop_latched);
  EXPECT_EQ(sup.snapshot().estop_reason, CS::ESTOP_TRAJECTORY_PATH_VELOCITY);

  // Redundant operator CMD_ESTOP with stale epoch/revision succeeds and preserves root cause.
  auto redundant = sup.handle_command(C::Request::CMD_ESTOP, 1, 1, "operator panic");
  EXPECT_TRUE(redundant.accepted);
  EXPECT_TRUE(redundant.effects.send_estop_cmd);
  EXPECT_EQ(sup.snapshot().estop_reason, CS::ESTOP_TRAJECTORY_PATH_VELOCITY);

  // Out-of-order / stale controller status from old epoch ignored.
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 2000, 999));
  EXPECT_EQ(sup.snapshot().controller_epoch, 2001ULL);
  EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);

  // A) mode_epoch abort during recovery: if a NEW E-STOP episode (mode_epoch > initial) arrives
  //    during WAIT_SETTLE, recovery MUST abort back to STATE_ESTOP!
  uint64_t seq2 = 2;
  sup.observe_controller(make_ctrl(CS::MODE_ESTOP, 2001, seq2++, CS::ESTOP_TRAJECTORY_PATH_VELOCITY, 1));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RECOVER, 0, 0, "").accepted);
  ASSERT_EQ(sup.snapshot().state, S::STATE_RECOVERING);
  sup.observe_controller(make_ctrl(CS::MODE_ESTOP, 2001, seq2++, CS::ESTOP_EXTERNAL, 2));
  EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);

  // B) on_recovery_failed returns cleanly to STATE_ESTOP.
  sup.observe_controller(make_ctrl(CS::MODE_ESTOP, 2001, seq2++, CS::ESTOP_TRAJECTORY_PATH_VELOCITY, 2));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RECOVER, 0, 0, "").accepted);
  sup.on_recovery_failed(sup.active_session(), "CTC rejected CMD_CLEAR_ESTOP");
  EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);

  // C) E-STOP re-entry during POST_SETTLE aborts back to STATE_ESTOP!
  sup.observe_controller(make_ctrl(CS::MODE_ESTOP, 2001, seq2++, CS::ESTOP_TRAJECTORY_PATH_VELOCITY, 2));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RECOVER, 0, 0, "").accepted);
  ASSERT_TRUE(pump_studio_until(
    sup, CS::MODE_ESTOP, 2001, seq2, 2,
    [&](const StudioSupervisor::Snapshot &, const StudioSupervisor::Effects & fx) {
      return sup.recovery_subphase() == StudioSupervisor::RecoverySubPhase::ENABLE_NORMAL && fx.wake_worker;
    },
    CS::ESTOP_TRAJECTORY_PATH_VELOCITY));
  // Controller enters NORMAL (mode_epoch = 3) -> POST_SETTLE.
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 2001, seq2++, CS::ESTOP_NONE, 3));
  EXPECT_EQ(sup.recovery_subphase(), StudioSupervisor::RecoverySubPhase::POST_SETTLE);
  // New E-STOP during POST_SETTLE -> aborts back to STATE_ESTOP!
  sup.observe_controller(make_ctrl(CS::MODE_ESTOP, 2001, seq2++, CS::ESTOP_EXTERNAL, 4));
  EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);

  // D) Full clean recovery -> STATE_COMPILED_READY.
  sup.observe_controller(make_ctrl(CS::MODE_ESTOP, 2001, seq2++, CS::ESTOP_EXTERNAL, 4));
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RECOVER, 0, 0, "recover").accepted);
  ASSERT_TRUE(pump_studio_until(
    sup, CS::MODE_ESTOP, 2001, seq2, 4,
    [&](const StudioSupervisor::Snapshot &, const StudioSupervisor::Effects & fx) {
      return sup.recovery_subphase() == StudioSupervisor::RecoverySubPhase::ENABLE_NORMAL && fx.wake_worker;
    },
    CS::ESTOP_EXTERNAL));
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 2001, seq2++, CS::ESTOP_NONE, 5));
  ASSERT_TRUE(pump_studio_until(
    sup, CS::MODE_NORMAL, 2001, seq2, 5,
    [](const StudioSupervisor::Snapshot & snap, const StudioSupervisor::Effects &) {
      return snap.state == S::STATE_COMPILED_READY;
    }));
  EXPECT_FALSE(sup.snapshot().estop_latched);

  // E) Joint-states freshness watchdog (> 100 ms) during RUNNING latches E-STOP.
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  std::this_thread::sleep_for(std::chrono::milliseconds(130));
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 2001, seq2++, CS::ESTOP_NONE, 5));  // ctrl fresh, joint stale
  auto fx_wd_joint = sup.watchdog();
  EXPECT_TRUE(fx_wd_joint.send_estop_cmd);
  EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);

  // F) CMD_RECOVER in-flight E-STOP guard (< 300 ms while controller still MODE_NORMAL) rejected!
  sup.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
  auto rec_early = sup.handle_command(C::Request::CMD_RECOVER, 0, 0, "");
  EXPECT_FALSE(rec_early.accepted);
  EXPECT_NE(rec_early.message.find("in flight"), std::string::npos);

  // G) Controller-status freshness watchdog (> 250 ms while keeping joints fresh) latches E-STOP + hint.
  {
    StudioSupervisor sup_c;
    uint64_t seq_c = 1;
    sup_c.observe_controller(make_ctrl(CS::MODE_NORMAL, 3000, seq_c++));
    sup_c.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
    sup_c.on_compile_succeeded("p_wd", 1, 1, 1);
    ASSERT_TRUE(sup_c.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
    for (int k = 0; k < 10; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      sup_c.observe_joint_state(true, 0.0, true, lite6_interfaces::shm::steady_now_ns());
    }
    auto fx_wd_ctrl = sup_c.watchdog();
    EXPECT_TRUE(fx_wd_ctrl.send_estop_cmd);
    EXPECT_EQ(sup_c.snapshot().state, S::STATE_ESTOP);
    EXPECT_NE(sup_c.snapshot().detail.find("Reactivate"), std::string::npos);
  }
}

}  // namespace

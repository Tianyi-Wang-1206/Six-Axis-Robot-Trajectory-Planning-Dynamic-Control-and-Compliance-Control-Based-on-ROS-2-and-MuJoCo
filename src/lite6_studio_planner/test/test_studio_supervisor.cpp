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
#include <utility>
#include <vector>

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

// ---------------------------------------------------------------------------
// Shared helpers for the focused StudioSupervisor contract tests below.
// ---------------------------------------------------------------------------
::testing::AssertionResult HasFragment(const std::string & text, const std::string & fragment)
{
  if (text.find(fragment) != std::string::npos) {
    return ::testing::AssertionSuccess();
  }
  return ::testing::AssertionFailure() << "\"" << fragment << "\" not found in:\n" << text;
}

size_t count_fragment(const std::string & text, const std::string & fragment)
{
  size_t count = 0;
  for (size_t pos = text.find(fragment); pos != std::string::npos;
    pos = text.find(fragment, pos + fragment.size()))
  {
    ++count;
  }
  return count;
}

int64_t now_ns()
{
  return lite6_interfaces::shm::steady_now_ns();
}

// Fresh controller and joint observations; max_abs_dq above 0.015 rad/s means "moving".
void refresh(
  StudioSupervisor & sup, uint8_t mode, uint64_t epoch, uint64_t & seq, double max_abs_dq = 0.0,
  uint8_t estop_reason = CS::ESTOP_NONE, uint64_t mode_epoch = 1)
{
  sup.observe_controller(make_ctrl(mode, epoch, seq++, estop_reason, mode_epoch));
  sup.observe_joint_state(true, max_abs_dq, true, now_ns());
}

void boot_ready(StudioSupervisor & sup, uint64_t epoch, uint64_t & seq, bool load_program = true)
{
  refresh(sup, CS::MODE_NORMAL, epoch, seq);
  ASSERT_EQ(sup.snapshot().state, S::STATE_IDLE);
  if (load_program) {
    sup.on_compile_succeeded("prog", 4, 1, 1);
    ASSERT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);
  }
}

bool no_effects(const StudioSupervisor::Effects & fx)
{
  return !fx.cancel_controller_goals && !fx.send_estop_cmd && !fx.send_enter_normal_cmd &&
         !fx.wake_worker;
}

// ---------------------------------------------------------------------------
// 4. Command Precondition Matrix: Every Rejection Is Explicit and Side-Effect Free,
//    STOP From PAUSED (Both Branches), Lost-Controller RECOVER Hint & Latched RESET_FAULT
// ---------------------------------------------------------------------------
TEST(StudioSupervisorTest, CommandPreconditionMatrixRejectsWithoutSideEffects)
{
  StudioSupervisor sup;
  uint64_t seq = 1;
  ASSERT_NO_FATAL_FAILURE(boot_ready(sup, 4000, seq, false));

  auto expect_rejected = [&](uint8_t command, const std::string & fragment) {
    const auto before = sup.snapshot();
    const auto res = sup.handle_command(command, 0, 0, "");
    EXPECT_FALSE(res.accepted) << "command=" << static_cast<int>(command);
    EXPECT_TRUE(HasFragment(res.message, fragment)) << "command=" << static_cast<int>(command);
    EXPECT_TRUE(no_effects(res.effects)) << "command=" << static_cast<int>(command);
    EXPECT_EQ(res.prev_state, before.state);
    EXPECT_EQ(res.state, before.state);
    EXPECT_EQ(res.revision, before.revision);
    EXPECT_EQ(res.planner_epoch, sup.planner_epoch());
    const auto after = sup.snapshot();
    EXPECT_EQ(after.state, before.state);
    EXPECT_EQ(after.revision, before.revision);
    EXPECT_EQ(after.detail, before.detail);
  };

  // A) IDLE without a program.
  expect_rejected(C::Request::CMD_RUN, "RUN requires STATE_COMPILED_READY with a valid compiled program");
  expect_rejected(C::Request::CMD_RESUME, "RESUME is only valid from STATE_PAUSED");
  expect_rejected(C::Request::CMD_STEP, "STEP requires STATE_COMPILED_READY or STATE_PAUSED");
  expect_rejected(C::Request::CMD_PAUSE, "PAUSE is only valid while RUNNING or STEPPING");
  expect_rejected(C::Request::CMD_STOP, "STOP is only valid from RUNNING, STEPPING, or PAUSED");
  expect_rejected(C::Request::CMD_RECOVER, "RECOVER is only valid in STATE_ESTOP");
  expect_rejected(C::Request::CMD_RESET_FAULT, "RESET_FAULT is only valid in STATE_FAULT");
  expect_rejected(250, "Unknown StudioCommand value");

  // B) COMPILED_READY: a moving arm or stale joint telemetry blocks RUN and STEP.
  sup.on_compile_succeeded("prog_matrix", 3, 1, 1);
  ASSERT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);
  refresh(sup, CS::MODE_NORMAL, 4000, seq, 0.05);
  expect_rejected(C::Request::CMD_RUN, "RUN requires fresh telemetry, stationary joints");
  expect_rejected(C::Request::CMD_STEP, "STEP requires fresh telemetry, stationary joints");
  refresh(sup, CS::MODE_NORMAL, 4000, seq);
  std::this_thread::sleep_for(std::chrono::milliseconds(130));
  sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 4000, seq++));
  expect_rejected(C::Request::CMD_RUN, "RUN requires fresh telemetry, stationary joints");

  // C) RUNNING: program cannot be cleared; PAUSED: moving arm blocks RESUME/STEP.
  refresh(sup, CS::MODE_NORMAL, 4000, seq);
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  expect_rejected(C::Request::CMD_CLEAR_PROGRAM, "Cannot clear program while robot is active");
  expect_rejected(C::Request::CMD_RESET_FAULT, "RESET_FAULT is only valid in STATE_FAULT");
  expect_rejected(C::Request::CMD_RECOVER, "RECOVER is only valid in STATE_ESTOP");
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_PAUSE, 0, 0, "").accepted);
  sup.on_pause_settled(sup.active_session(), 7, 2, 1, 40.0, 30.0);
  ASSERT_EQ(sup.snapshot().state, S::STATE_PAUSED);
  expect_rejected(C::Request::CMD_PAUSE, "PAUSE is only valid while RUNNING or STEPPING");
  refresh(sup, CS::MODE_NORMAL, 4000, seq, 0.05);
  expect_rejected(C::Request::CMD_RESUME, "RESUME requires fresh telemetry, stationary joints");
  expect_rejected(C::Request::CMD_STEP, "STEP requires fresh telemetry, stationary joints");

  // D) STOP from PAUSED with the controller in NORMAL resets the cursor without motion.
  refresh(sup, CS::MODE_NORMAL, 4000, seq);
  {
    const uint64_t paused_session = sup.active_session();
    const auto stop = sup.handle_command(C::Request::CMD_STOP, 0, 0, "");
    ASSERT_TRUE(stop.accepted) << stop.message;
    EXPECT_TRUE(no_effects(stop.effects));
    EXPECT_EQ(stop.prev_state, S::STATE_PAUSED);
    const auto snap = sup.snapshot();
    EXPECT_EQ(snap.state, S::STATE_COMPILED_READY);
    EXPECT_EQ(snap.detail, "Stopped from PAUSED; cursor reset to start");
    EXPECT_EQ(snap.current_block_index, 0);
    EXPECT_EQ(snap.current_statement_index, -1);
    EXPECT_DOUBLE_EQ(snap.total_progress_percent, 0.0);
    EXPECT_GT(sup.active_session(), paused_session);
    EXPECT_TRUE(sup.stop_requested(paused_session)) << "The paused session must be retired";
  }

  // E) PAUSED while the controller still reports the impedance trajectory mode (paused inside
  //    a compliant block): CLEAR is refused and STOP must route through STOPPING.
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  sup.observe_controller(make_ctrl(CS::MODE_CARTESIAN_IMPEDANCE_TRAJECTORY, 4000, seq++));
  ASSERT_EQ(sup.snapshot().state, S::STATE_RUNNING) << "Impedance trajectory mode is legal while running";
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_PAUSE, 0, 0, "").accepted);
  sup.on_pause_settled(sup.active_session(), 9, 3, 2, 10.0, 60.0);
  ASSERT_EQ(sup.snapshot().state, S::STATE_PAUSED);
  sup.observe_joint_state(true, 0.0, true, now_ns());
  expect_rejected(C::Request::CMD_CLEAR_PROGRAM, "Controller is not in MODE_NORMAL");
  expect_rejected(C::Request::CMD_RESUME, "RESUME requires fresh telemetry, stationary joints, and controller in MODE_NORMAL");
  {
    const auto stop = sup.handle_command(C::Request::CMD_STOP, 0, 0, "");
    ASSERT_TRUE(stop.accepted) << stop.message;
    EXPECT_TRUE(stop.effects.cancel_controller_goals);
    EXPECT_TRUE(stop.effects.wake_worker);
    EXPECT_EQ(sup.snapshot().state, S::STATE_STOPPING);
    EXPECT_EQ(sup.snapshot().detail, "Stopping from PAUSED; returning controller to MODE_NORMAL");
    const uint64_t stopping_session = sup.active_session();
    EXPECT_TRUE(sup.stop_requested(stopping_session));
    EXPECT_FALSE(sup.can_dispatch(stopping_session, false));
    refresh(sup, CS::MODE_NORMAL, 4000, seq);
    sup.on_stop_completed(stopping_session);
    EXPECT_EQ(sup.snapshot().state, S::STATE_COMPILED_READY);
  }

  // F) ESTOP: incompatible controller mode, lost controller and stale joints each block RECOVER;
  //    clearing the program is still allowed and leaves the latch in place.
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_ESTOP, 0, 0, "matrix").accepted);
  ASSERT_EQ(sup.snapshot().state, S::STATE_ESTOP);
  refresh(sup, CS::MODE_TEACH, 4000, seq);
  EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);
  expect_rejected(C::Request::CMD_RECOVER, "RECOVER requires controller in MODE_ESTOP (or already MODE_NORMAL)");
  refresh(sup, CS::MODE_ESTOP, 4000, seq, 0.0, CS::ESTOP_EXTERNAL);
  std::this_thread::sleep_for(std::chrono::milliseconds(130));
  sup.observe_controller(make_ctrl(CS::MODE_ESTOP, 4000, seq++, CS::ESTOP_EXTERNAL));
  expect_rejected(C::Request::CMD_RECOVER, "RECOVER requires fresh /joint_states and /ctc_controller/status");
  for (int k = 0; k < 10; ++k) {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    sup.observe_joint_state(true, 0.0, true, now_ns());
  }
  expect_rejected(C::Request::CMD_RECOVER, "RECOVER requires fresh /ctc_controller/status.\n");
  expect_rejected(C::Request::CMD_RECOVER, "Reactivate it with");
  {
    const auto clear = sup.handle_command(C::Request::CMD_CLEAR_PROGRAM, 0, 0, "");
    ASSERT_TRUE(clear.accepted) << clear.message;
    const auto snap = sup.snapshot();
    EXPECT_EQ(snap.state, S::STATE_ESTOP);
    EXPECT_TRUE(snap.estop_latched);
    EXPECT_TRUE(snap.loaded_program_id.empty());
    EXPECT_EQ(snap.total_blocks, 0);
  }

  // G) A controller restart during RECOVERING faults (-12) while the E-STOP latch remains, so
  //    RESET_FAULT must point the operator back to RECOVER.
  refresh(sup, CS::MODE_ESTOP, 4000, seq, 0.0, CS::ESTOP_EXTERNAL);
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RECOVER, 0, 0, "").accepted);
  ASSERT_EQ(sup.snapshot().state, S::STATE_RECOVERING);
  uint64_t seq_new = 1;
  const auto fx_restart = sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 4001, seq_new++));
  EXPECT_TRUE(fx_restart.cancel_controller_goals);
  EXPECT_EQ(sup.snapshot().state, S::STATE_FAULT);
  EXPECT_EQ(sup.snapshot().last_error_code, -12);
  EXPECT_TRUE(HasFragment(sup.snapshot().detail, "controller_epoch changed"));
  EXPECT_TRUE(sup.snapshot().estop_latched);
  sup.observe_joint_state(true, 0.0, true, now_ns());
  expect_rejected(C::Request::CMD_RESET_FAULT, "Controller is in E-STOP; issue CMD_RECOVER instead");

  // H) FAULT from an incompatible external mode; RESET_FAULT needs fresh telemetry.
  {
    StudioSupervisor fault;
    uint64_t fseq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_ready(fault, 4100, fseq));
    fault.observe_controller(make_ctrl(CS::MODE_TEACH, 4100, fseq++));
    EXPECT_EQ(fault.snapshot().state, S::STATE_FAULT);
    EXPECT_EQ(fault.snapshot().last_error_code, -11);
    EXPECT_TRUE(HasFragment(fault.snapshot().detail, "incompatible mode for trajectory execution"));
    std::this_thread::sleep_for(std::chrono::milliseconds(130));
    fault.observe_controller(make_ctrl(CS::MODE_NORMAL, 4100, fseq++));
    const auto stale = fault.handle_command(C::Request::CMD_RESET_FAULT, 0, 0, "");
    EXPECT_FALSE(stale.accepted);
    EXPECT_TRUE(HasFragment(stale.message, "RESET_FAULT requires fresh telemetry"));
    fault.observe_joint_state(true, 0.0, true, now_ns());
    const auto reset = fault.handle_command(C::Request::CMD_RESET_FAULT, 0, 0, "");
    ASSERT_TRUE(reset.accepted) << reset.message;
    EXPECT_FALSE(reset.effects.send_enter_normal_cmd) << "Controller already NORMAL: synchronous reset";
    EXPECT_EQ(fault.snapshot().state, S::STATE_COMPILED_READY);
    EXPECT_EQ(fault.snapshot().last_error_code, 0);
  }
}

// ---------------------------------------------------------------------------
// 5. Controller E-STOP Reason Descriptions, Unexpected Modes During Recovery,
//    Mid-Run Controller Restart, E-STOP Command Retry Pacing & Lost-Controller Hint
// ---------------------------------------------------------------------------
TEST(StudioSupervisorTest, EstopReasonsUnexpectedModesRetryPacingAndControllerLostHint)
{
  const std::vector<std::pair<uint8_t, std::string>> reasons = {
    {CS::ESTOP_NONE, "E-STOP active"},
    {CS::ESTOP_EXTERNAL, "External E-STOP"},
    {CS::ESTOP_COMPLIANCE_POSITION_LIMIT, "Compliance joint position limit exceeded"},
    {CS::ESTOP_COMPLIANCE_VELOCITY_LIMIT, "Compliance joint velocity limit exceeded"},
    {CS::ESTOP_COMPLIANCE_SATURATION, "Compliance effort saturation timeout"},
    {CS::ESTOP_TRAJECTORY_PATH_POSITION, "Rigid trajectory path position tolerance violated"},
    {CS::ESTOP_TRAJECTORY_PATH_VELOCITY, "Rigid trajectory path velocity tolerance violated"},
    {CS::ESTOP_TRAJECTORY_GOAL_TIMEOUT, "Rigid trajectory settling deadline exceeded"},
    {CS::ESTOP_TRAJECTORY_SATURATION, "Rigid trajectory effort saturation timeout"},
    {CS::ESTOP_TRAJECTORY_MODE_CHANGED, "Controller mode changed mid-trajectory"},
    {CS::ESTOP_INVALID_STATE, "Non-finite joint feedback detected"},
    {CS::ESTOP_INVALID_COMMAND, "Non-finite control effort computed"},
    {CS::ESTOP_COMMAND_WRITE, "Effort interface write failure"},
    {CS::ESTOP_CONTROL_EXCEPTION, "Controller update exception"},
    {CS::ESTOP_IMPEDANCE_TRAJECTORY_DEVIATION, "Impedance trajectory deviation tolerance exceeded"},
    {CS::ESTOP_IMPEDANCE_TRAJECTORY_GOAL_TIMEOUT, "Impedance trajectory goal settling deadline exceeded"},
    {CS::ESTOP_COMPLIANCE_STOPPING_TIMEOUT, "Compliance/impedance exit deceleration timed out"},
    {200, "Controller E-STOP latched"},
  };
  for (const auto & [reason, text] : reasons) {
    SCOPED_TRACE("reason=" + std::to_string(reason));
    StudioSupervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_ready(sup, 4200, seq));
    const auto fx = sup.observe_controller(make_ctrl(CS::MODE_ESTOP, 4200, seq++, reason));
    EXPECT_FALSE(fx.send_estop_cmd) << "The controller already latched; no echo";
    EXPECT_TRUE(fx.cancel_controller_goals);
    EXPECT_TRUE(fx.wake_worker);
    const auto snap = sup.snapshot();
    EXPECT_EQ(snap.state, S::STATE_ESTOP);
    EXPECT_TRUE(snap.estop_latched);
    EXPECT_EQ(snap.detail, text);
    // An unspecified controller latch is classified as external rather than "none".
    EXPECT_EQ(snap.estop_reason, reason == CS::ESTOP_NONE ? CS::ESTOP_EXTERNAL : reason);
  }

  // Unexpected compliance mode while recovering re-latches with a mode-change reason.
  {
    StudioSupervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_ready(sup, 4300, seq));
    refresh(sup, CS::MODE_ESTOP, 4300, seq, 0.0, CS::ESTOP_EXTERNAL);
    ASSERT_TRUE(sup.handle_command(C::Request::CMD_RECOVER, 0, 0, "").accepted);
    const auto fx = sup.observe_controller(make_ctrl(CS::MODE_CARTESIAN_IMPEDANCE, 4300, seq++));
    EXPECT_TRUE(fx.send_estop_cmd);
    EXPECT_TRUE(fx.cancel_controller_goals);
    EXPECT_EQ(sup.snapshot().state, S::STATE_ESTOP);
    EXPECT_EQ(sup.snapshot().estop_reason, CS::ESTOP_TRAJECTORY_MODE_CHANGED);
    EXPECT_EQ(sup.snapshot().detail, "Unexpected compliance/impedance mode during E-STOP recovery");
  }

  // A controller restart (new epoch) in NORMAL mid-run faults instead of continuing blindly.
  {
    StudioSupervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_ready(sup, 4400, seq));
    ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
    const uint64_t run_session = sup.active_session();
    const auto fx = sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 4401, 1));
    EXPECT_TRUE(fx.cancel_controller_goals);
    EXPECT_EQ(sup.snapshot().state, S::STATE_FAULT);
    EXPECT_EQ(sup.snapshot().last_error_code, -12);
    EXPECT_EQ(sup.snapshot().controller_epoch, 4401ULL);
    EXPECT_TRUE(sup.stop_requested(run_session)) << "The faulted run session must be retired";
  }

  // E-STOP command retries toward a controller that still reports NORMAL are paced at 150 ms.
  {
    StudioSupervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_ready(sup, 4500, seq));
    const auto estop = sup.handle_command(C::Request::CMD_ESTOP, 0, 0, "");
    ASSERT_TRUE(estop.accepted);
    EXPECT_TRUE(estop.effects.send_estop_cmd);
    EXPECT_EQ(sup.snapshot().detail, "Operator commanded E-STOP");
    EXPECT_EQ(sup.snapshot().estop_reason, CS::ESTOP_EXTERNAL);
    EXPECT_FALSE(sup.watchdog().send_estop_cmd) << "Retry inside the 150 ms pacing window";
    std::this_thread::sleep_for(std::chrono::milliseconds(170));
    refresh(sup, CS::MODE_NORMAL, 4500, seq);
    EXPECT_TRUE(sup.watchdog().send_estop_cmd);
    EXPECT_FALSE(sup.watchdog().send_estop_cmd);
    refresh(sup, CS::MODE_ESTOP, 4500, seq, 0.0, CS::ESTOP_EXTERNAL);
    std::this_thread::sleep_for(std::chrono::milliseconds(170));
    refresh(sup, CS::MODE_ESTOP, 4500, seq, 0.0, CS::ESTOP_EXTERNAL);
    EXPECT_FALSE(sup.watchdog().send_estop_cmd) << "Controller confirmed the latch";
  }

  // Lost controller heartbeat while idle: the reactivation hint is shown once, without any
  // state change or effect, and disappears when the controller reports again.
  {
    StudioSupervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_ready(sup, 4600, seq));
    const std::string ready_detail = sup.snapshot().detail;
    for (int k = 0; k < 10; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      sup.observe_joint_state(true, 0.0, true, now_ns());
    }
    EXPECT_TRUE(no_effects(sup.watchdog()));
    EXPECT_TRUE(no_effects(sup.watchdog()));
    const auto lost = sup.snapshot();
    EXPECT_EQ(lost.state, S::STATE_COMPILED_READY);
    EXPECT_FALSE(lost.controller_fresh);
    EXPECT_EQ(count_fragment(lost.detail, "Reactivate it with"), 1u);
    sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 4600, seq++));
    EXPECT_EQ(count_fragment(sup.snapshot().detail, "Reactivate it with"), 0u);
    EXPECT_EQ(sup.snapshot().detail, ready_detail);
  }
}

// ---------------------------------------------------------------------------
// 6. Worker-Facing API Is Session-Scoped: Dispatch Gating, Progress & Impedance-Error
//    Telemetry, Stale-Session Callbacks, Stop Races and Compile Failure Bookkeeping
// ---------------------------------------------------------------------------
TEST(StudioSupervisorTest, WorkerApiIsSessionScopedAndIgnoresStaleCallbacks)
{
  StudioSupervisor sup;
  uint64_t seq = 1;
  ASSERT_NO_FATAL_FAILURE(boot_ready(sup, 4700, seq));
  EXPECT_TRUE(sup.is_fresh_joint());
  EXPECT_EQ(sup.current_state(), S::STATE_COMPILED_READY);

  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const uint64_t s1 = sup.active_session();
  EXPECT_EQ(sup.state_and_session(), std::make_pair(S::STATE_RUNNING, s1));
  EXPECT_TRUE(sup.can_dispatch(s1, true));
  EXPECT_FALSE(sup.can_dispatch(s1 + 1, false));
  EXPECT_FALSE(sup.stop_requested(s1));

  // Progress and impedance telemetry only accept the active session.
  sup.update_execution_progress(s1, 7, 2, 1, 50.0, 25.0);
  sup.update_execution_progress(s1 - 1, 99, 99, 3, 99.0, 99.0);
  sup.update_impedance_errors(s1, {0.01, -0.02, 0.03}, {0.1, 0.2, -0.3});
  sup.update_impedance_errors(s1 - 1, {9.0, 9.0, 9.0}, {9.0, 9.0, 9.0});
  {
    const auto snap = sup.snapshot();
    EXPECT_EQ(snap.current_line_number, 7);
    EXPECT_EQ(snap.current_statement_index, 2);
    EXPECT_EQ(snap.current_block_index, 1);
    EXPECT_DOUBLE_EQ(snap.block_progress_percent, 50.0);
    EXPECT_DOUBLE_EQ(snap.total_progress_percent, 25.0);
    EXPECT_DOUBLE_EQ(snap.cartesian_pos_error_m[1], -0.02);
    EXPECT_DOUBLE_EQ(snap.cartesian_rot_error_rad[2], -0.3);
  }
  sup.clear_impedance_errors();
  EXPECT_DOUBLE_EQ(sup.snapshot().cartesian_pos_error_m[0], 0.0);
  EXPECT_DOUBLE_EQ(sup.snapshot().cartesian_rot_error_rad[1], 0.0);

  // PAUSE: dispatch honoring the pause stops, the in-flight block may still finish.
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_PAUSE, 0, 0, "").accepted);
  EXPECT_FALSE(sup.can_dispatch(s1, true));
  EXPECT_TRUE(sup.can_dispatch(s1, false));
  EXPECT_TRUE(sup.pause_requested(s1));
  EXPECT_FALSE(sup.pause_requested(s1 + 1));
  sup.on_pause_settled(s1, 8, 3, 1, 60.0, 30.0);
  ASSERT_EQ(sup.current_state(), S::STATE_PAUSED);
  EXPECT_EQ(sup.state_and_session(), std::make_pair(S::STATE_PAUSED, s1));
  EXPECT_FALSE(sup.pause_requested(s1));
  // Deferral notes only apply while a pause is pending.
  const std::string paused_detail = sup.snapshot().detail;
  sup.note_pause_deferred("not pending", 1.0);
  EXPECT_EQ(sup.snapshot().detail, paused_detail);

  // RESUME starts a new session; callbacks from the old one are ignored.
  refresh(sup, CS::MODE_NORMAL, 4700, seq);
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RESUME, 0, 0, "").accepted);
  const uint64_t s2 = sup.active_session();
  EXPECT_GT(s2, s1);
  EXPECT_TRUE(sup.stop_requested(s1));
  const uint64_t revision = sup.snapshot().revision;
  sup.on_program_completed(s1);
  sup.on_step_block_done(s1, false, 4, 1, 1, 100.0);
  sup.on_pause_settled(s1, 1, 1, 1, 1.0, 1.0);
  sup.on_stop_completed(s1);
  sup.on_recovery_failed(s1, "stale");
  StudioSupervisor::Effects stale_fx;
  sup.on_execution_fault(s1, -5, "stale fault", true, stale_fx);
  EXPECT_TRUE(no_effects(stale_fx));
  EXPECT_EQ(sup.current_state(), S::STATE_RUNNING);
  EXPECT_EQ(sup.snapshot().revision, revision) << "Stale-session callbacks must not notify";
  // Recovery failure outside RECOVERING is ignored even for the active session.
  sup.on_recovery_failed(s2, "not recovering");
  EXPECT_EQ(sup.current_state(), S::STATE_RUNNING);

  // STOP while running: a late pause settlement completes the stop instead of pausing.
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_STOP, 0, 0, "").accepted);
  EXPECT_FALSE(sup.can_dispatch(s2, false));
  sup.on_pause_settled(s2, 9, 4, 2, 70.0, 80.0);
  EXPECT_EQ(sup.current_state(), S::STATE_COMPILED_READY);
  EXPECT_EQ(sup.snapshot().detail, "Program execution stopped cleanly");
  EXPECT_DOUBLE_EQ(sup.snapshot().total_progress_percent, 0.0);

  // A transient fault during STOPPING while the controller is not yet NORMAL keeps stopping
  // and asks the worker to finish returning the controller to NORMAL.
  refresh(sup, CS::MODE_NORMAL, 4700, seq);
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const uint64_t s3 = sup.active_session();
  sup.observe_controller(make_ctrl(CS::MODE_CARTESIAN_IMPEDANCE_TRAJECTORY, 4700, seq++));
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_STOP, 0, 0, "").accepted);
  StudioSupervisor::Effects fx;
  sup.on_execution_fault(s3, -5, "transient", false, fx);
  EXPECT_EQ(sup.current_state(), S::STATE_STOPPING);
  EXPECT_TRUE(fx.cancel_controller_goals);
  EXPECT_TRUE(fx.wake_worker);
  EXPECT_FALSE(fx.send_estop_cmd);
  refresh(sup, CS::MODE_NORMAL, 4700, seq);
  sup.on_stop_completed(s3);
  EXPECT_EQ(sup.current_state(), S::STATE_COMPILED_READY);

  // An execution fault that requests E-STOP latches it and keeps the root cause reason.
  ASSERT_TRUE(sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  StudioSupervisor::Effects estop_fx;
  sup.on_execution_fault(sup.active_session(), -9, "Gripper lost the object", true, estop_fx);
  EXPECT_TRUE(estop_fx.send_estop_cmd);
  EXPECT_TRUE(estop_fx.cancel_controller_goals);
  EXPECT_EQ(sup.current_state(), S::STATE_ESTOP);
  EXPECT_EQ(sup.snapshot().detail, "Gripper lost the object");
  EXPECT_EQ(sup.snapshot().estop_reason, CS::ESTOP_EXTERNAL);

  // Compile failure bookkeeping without a loaded program, and a zero request id is ignored.
  {
    StudioSupervisor idle;
    uint64_t iseq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_ready(idle, 4800, iseq, false));
    const uint64_t before = idle.snapshot().revision;
    idle.on_compile_failed(0);
    EXPECT_EQ(idle.snapshot().revision, before);
    idle.on_compile_dry_run(0);
    EXPECT_EQ(idle.snapshot().revision, before);
    idle.on_compile_failed(31);
    EXPECT_EQ(idle.snapshot().last_compile_request_id, 31ULL);
    EXPECT_EQ(idle.snapshot().detail, "Compilation failed");
    EXPECT_EQ(idle.current_state(), S::STATE_IDLE);
    // A repeated dry-run id is not re-announced.
    idle.on_compile_dry_run(32);
    const uint64_t after_dry_run = idle.snapshot().revision;
    idle.on_compile_dry_run(32);
    EXPECT_EQ(idle.snapshot().revision, after_dry_run);
    std::this_thread::sleep_for(std::chrono::milliseconds(130));
    EXPECT_FALSE(idle.is_fresh_joint());
  }
}

// ---------------------------------------------------------------------------
// 7. Deadline Watchdogs (Real Time, ~10 s): Pause (10 s) -> Controlled Stop, Controlled Stop
//    (5 s) -> E-STOP, Recovery Settle (8 s) -> E-STOP, Async Fault Reset (3 s) Expiry, and the
//    2 s Controller-Outage Epoch Filter Reset. Each fires on time, never prematurely.
// ---------------------------------------------------------------------------
TEST(StudioSupervisorTest, DeadlineWatchdogsEscalateOnTimeAndNeverEarly)
{
  using Clock = std::chrono::steady_clock;
  using std::chrono::seconds;
  StudioSupervisor pause_sup, stop_sup, recover_sup, fault_sup, epoch_sup;
  uint64_t seq_p = 1, seq_s = 1, seq_r = 1, seq_f = 1, seq_e = 10;
  ASSERT_NO_FATAL_FAILURE(boot_ready(pause_sup, 5000, seq_p));
  ASSERT_NO_FATAL_FAILURE(boot_ready(stop_sup, 5001, seq_s));
  ASSERT_NO_FATAL_FAILURE(boot_ready(recover_sup, 5002, seq_r));
  ASSERT_NO_FATAL_FAILURE(boot_ready(fault_sup, 5003, seq_f));
  ASSERT_NO_FATAL_FAILURE(boot_ready(epoch_sup, 5004, seq_e));

  // Arm every deadline; each clock starts before the command that arms it.
  ASSERT_TRUE(pause_sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const auto pause_start = Clock::now();
  ASSERT_TRUE(pause_sup.handle_command(C::Request::CMD_PAUSE, 0, 0, "").accepted);

  ASSERT_TRUE(stop_sup.handle_command(C::Request::CMD_RUN, 0, 0, "").accepted);
  const auto stop_start = Clock::now();
  ASSERT_TRUE(stop_sup.handle_command(C::Request::CMD_STOP, 0, 0, "").accepted);
  ASSERT_EQ(stop_sup.current_state(), S::STATE_STOPPING);

  refresh(recover_sup, CS::MODE_ESTOP, 5002, seq_r, 0.0, CS::ESTOP_EXTERNAL);
  ASSERT_EQ(recover_sup.current_state(), S::STATE_ESTOP);
  const auto recover_start = Clock::now();
  ASSERT_TRUE(recover_sup.handle_command(C::Request::CMD_RECOVER, 0, 0, "").accepted);

  fault_sup.observe_controller(make_ctrl(CS::MODE_CARTESIAN_IMPEDANCE, 5003, seq_f++));
  ASSERT_EQ(fault_sup.current_state(), S::STATE_FAULT);
  fault_sup.observe_joint_state(true, 0.0, true, now_ns());
  const auto fault_start = Clock::now();
  const auto reset = fault_sup.handle_command(C::Request::CMD_RESET_FAULT, 0, 0, "");
  ASSERT_TRUE(reset.accepted) << reset.message;
  ASSERT_TRUE(reset.effects.send_enter_normal_cmd);

  epoch_sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 4999, 1));
  EXPECT_EQ(epoch_sup.snapshot().controller_epoch, 5004ULL) << "Older epoch must be filtered";
  const auto outage_start = Clock::now();

  Clock::duration pause_elapsed{}, stop_elapsed{}, recover_elapsed{}, fault_elapsed{};
  StudioSupervisor::Effects pause_fx, stop_fx, recover_fx;
  bool epoch_checked = false;
  const auto zero = Clock::duration{};
  const auto loop_deadline = Clock::now() + seconds(14);
  while (Clock::now() < loop_deadline &&
    (pause_elapsed == zero || stop_elapsed == zero || recover_elapsed == zero ||
    fault_elapsed == zero || !epoch_checked))
  {
    if (pause_elapsed == zero) {
      refresh(pause_sup, CS::MODE_NORMAL, 5000, seq_p);
      const auto fx = pause_sup.watchdog();
      if (pause_sup.current_state() != S::STATE_RUNNING) {
        pause_elapsed = Clock::now() - pause_start;
        pause_fx = fx;
      }
    }
    if (stop_elapsed == zero) {
      // The controller stays in its impedance mode, so the stop never completes.
      refresh(stop_sup, CS::MODE_CARTESIAN_IMPEDANCE_TRAJECTORY, 5001, seq_s);
      const auto fx = stop_sup.watchdog();
      if (stop_sup.current_state() != S::STATE_STOPPING) {
        stop_elapsed = Clock::now() - stop_start;
        stop_fx = fx;
      }
    }
    if (recover_elapsed == zero) {
      // The arm keeps moving faster than the settle threshold, so recovery never settles.
      refresh(recover_sup, CS::MODE_ESTOP, 5002, seq_r, 0.05, CS::ESTOP_EXTERNAL);
      const auto fx = recover_sup.watchdog();
      if (recover_sup.current_state() != S::STATE_RECOVERING) {
        recover_elapsed = Clock::now() - recover_start;
        recover_fx = fx;
      }
    }
    if (fault_elapsed == zero) {
      // The controller never returns to NORMAL after the asynchronous reset request.
      refresh(fault_sup, CS::MODE_CARTESIAN_IMPEDANCE, 5003, seq_f);
      (void)fault_sup.watchdog();
      if (HasFragment(fault_sup.snapshot().detail, "Automatic fault reset timed out")) {
        fault_elapsed = Clock::now() - fault_start;
      }
    }
    if (!epoch_checked) {
      epoch_sup.observe_joint_state(true, 0.0, true, now_ns());
      if (Clock::now() - outage_start > std::chrono::milliseconds(2100)) {
        // After a 2 s outage the monotonic epoch filter resets so a restarted controller with a
        // smaller epoch reconnects.
        epoch_sup.observe_controller(make_ctrl(CS::MODE_NORMAL, 17, 1));
        EXPECT_EQ(epoch_sup.snapshot().controller_epoch, 17ULL);
        EXPECT_TRUE(epoch_sup.snapshot().controller_fresh);
        EXPECT_EQ(epoch_sup.current_state(), S::STATE_COMPILED_READY);
        epoch_checked = true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  ASSERT_NE(pause_elapsed, zero) << "Pause deadline never fired";
  EXPECT_GE(pause_elapsed, seconds(10));
  EXPECT_LT(pause_elapsed, seconds(11));
  EXPECT_EQ(pause_sup.current_state(), S::STATE_STOPPING);
  EXPECT_TRUE(pause_fx.cancel_controller_goals);
  EXPECT_TRUE(pause_fx.wake_worker);
  EXPECT_FALSE(pause_fx.send_estop_cmd);
  EXPECT_EQ(pause_sup.snapshot().detail, "Pause deadline exceeded; stopping execution cleanly");
  EXPECT_TRUE(pause_sup.stop_requested(pause_sup.active_session()));

  ASSERT_NE(stop_elapsed, zero) << "Controlled stop deadline never fired";
  EXPECT_GE(stop_elapsed, seconds(5));
  EXPECT_LT(stop_elapsed, seconds(6));
  EXPECT_EQ(stop_sup.current_state(), S::STATE_ESTOP);
  EXPECT_TRUE(stop_fx.send_estop_cmd);
  EXPECT_EQ(stop_sup.snapshot().detail, "Controlled stop deadline exceeded; latched E-STOP");

  ASSERT_NE(recover_elapsed, zero) << "Recovery deadline never fired";
  EXPECT_GE(recover_elapsed, seconds(8));
  EXPECT_LT(recover_elapsed, seconds(9));
  EXPECT_EQ(recover_sup.current_state(), S::STATE_ESTOP);
  EXPECT_TRUE(recover_fx.cancel_controller_goals);
  EXPECT_TRUE(recover_sup.snapshot().estop_latched);
  EXPECT_EQ(recover_sup.snapshot().detail,
    "E-STOP recovery timed out; verify robot is stationary and retry RECOVER");

  ASSERT_NE(fault_elapsed, zero) << "Fault reset deadline never fired";
  EXPECT_GE(fault_elapsed, seconds(3));
  EXPECT_LT(fault_elapsed, seconds(4));
  EXPECT_EQ(fault_sup.current_state(), S::STATE_FAULT);
  // The expired reset request must not clear the fault when NORMAL arrives later.
  refresh(fault_sup, CS::MODE_NORMAL, 5003, seq_f);
  EXPECT_EQ(fault_sup.current_state(), S::STATE_FAULT);
  EXPECT_TRUE(epoch_checked);
}

}  // namespace

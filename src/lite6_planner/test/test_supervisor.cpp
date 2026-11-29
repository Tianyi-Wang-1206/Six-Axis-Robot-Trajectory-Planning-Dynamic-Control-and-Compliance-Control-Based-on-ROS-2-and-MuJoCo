#include <gtest/gtest.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "lite6_interfaces/msg/controller_status.hpp"
#include "lite6_interfaces/msg/supervisor_state.hpp"
#include "lite6_interfaces/shm_registers.hpp"
#include "lite6_interfaces/srv/controller_command.hpp"
#include "lite6_interfaces/srv/supervisor_command.hpp"
#include "lite6_kinematics/kinematics_engine.hpp"
#include "lite6_planner/motion_planner.hpp"
#include "lite6_planner/supervisor.hpp"

#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace
{

using lite6_planner::MotionError;
using lite6_planner::MotionPlanner;
using lite6_planner::Supervisor;
using S = lite6_interfaces::msg::SupervisorState;
using SC = lite6_interfaces::srv::SupervisorCommand;
using CS = lite6_interfaces::msg::ControllerStatus;
using CTC = lite6_interfaces::srv::ControllerCommand;
using Action = lite6_interfaces::action::IndustrialMotion;

CS make_status(
  uint8_t mode,
  uint64_t epoch = 100,
  uint64_t seq = 1,
  uint8_t estop_reason = CS::ESTOP_NONE)
{
  CS s;
  s.mode = mode;
  s.controller_epoch = epoch;
  s.status_seq = seq;
  s.mode_epoch = seq;
  s.estop_reason = estop_reason;
  return s;
}

// Resilient deadline-driven settling helper: refreshes both controller and joint telemetry
// before each watchdog() check (never sleeping after the final observation!) so it never
// flakes under CPU load or trips the 100 ms joint freshness timeout.
Supervisor::Effects settle_until(
  Supervisor & sup,
  uint8_t ctrl_mode,
  uint64_t ctrl_epoch,
  uint64_t & seq,
  const std::function<bool(const Supervisor::State &, const Supervisor::Effects &)> & pred,
  uint8_t estop_reason = CS::ESTOP_NONE,
  int timeout_ms = 2000)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    sup.observe_controller(make_status(ctrl_mode, ctrl_epoch, seq++, estop_reason));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    const auto fx = sup.watchdog();
    const auto snap = sup.snapshot();
    if (pred(snap, fx)) {
      return fx;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ADD_FAILURE() << "Timed out waiting for supervisor settle predicate (mode="
                << static_cast<int>(sup.snapshot().mode)
                << ", detail=" << sup.snapshot().detail << ")";
  return Supervisor::Effects{};
}

// Maintain stationary fresh observations for at least duration_ms, ending on a fresh observation.
void pump_stationary_ms(
  Supervisor & sup,
  uint8_t ctrl_mode,
  uint64_t ctrl_epoch,
  uint64_t & seq,
  int duration_ms,
  uint8_t estop_reason = CS::ESTOP_NONE)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(duration_ms);
  while (std::chrono::steady_clock::now() < end) {
    sup.observe_controller(make_status(ctrl_mode, ctrl_epoch, seq++, estop_reason));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  // Always refresh observations right before returning so freshness is 0 ms old.
  sup.observe_controller(make_status(ctrl_mode, ctrl_epoch, seq++, estop_reason));
  sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
}

geometry_msgs::msg::Pose make_ros_pose(
  double x, double y, double z, double roll, double pitch, double yaw)
{
  Eigen::Quaterniond q =
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
  q.normalize();
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.position.z = z;
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}

// ---------------------------------------------------------------------------
// 1. Boot, Optimistic Guards (Match & Mismatch), Anti-Echo E-STOP, Root-Cause
//    Preservation, ACK_REJECTED_SPEED Re-Settling & Full Recovery
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, BootGuardsEstopAntiEchoAndRecoverySequence)
{
  Supervisor sup;
  EXPECT_EQ(sup.snapshot().mode, S::MODE_INITIALIZING);

  uint64_t seq = 1;
  sup.observe_controller(make_status(CS::MODE_NORMAL, 500, seq++));
  sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
  auto snap = sup.snapshot();
  ASSERT_EQ(snap.mode, S::MODE_NORMAL);
  EXPECT_TRUE(snap.motion_allowed);

  // Stale planner_epoch and revision must be rejected on ordinary commands.
  SC::Request bad_epoch;
  bad_epoch.command = SC::Request::CMD_SET_PAYLOAD;
  bad_epoch.expected_planner_epoch = sup.planner_epoch() + 999;
  bad_epoch.payload_mass = 0.2;
  EXPECT_FALSE(sup.command(bad_epoch).accepted);

  SC::Request bad_rev;
  bad_rev.command = SC::Request::CMD_SET_PAYLOAD;
  bad_rev.expected_planner_epoch = sup.planner_epoch();
  bad_rev.expected_revision = snap.revision + 50;
  bad_rev.payload_mass = 0.2;
  EXPECT_FALSE(sup.command(bad_rev).accepted);

  // Matching (planner_epoch, revision) must SUCCEED!
  SC::Request good_pay;
  good_pay.command = SC::Request::CMD_SET_PAYLOAD;
  good_pay.expected_planner_epoch = sup.planner_epoch();
  good_pay.expected_revision = snap.revision;
  good_pay.payload_mass = 0.0;
  auto good_pay_rep = sup.command(good_pay);
  EXPECT_TRUE(good_pay_rep.accepted);
  EXPECT_EQ(good_pay_rep.effects.ctc_cmd, CTC::Request::CMD_SET_PAYLOAD);

  // Controller-reported compliance velocity E-STOP latches specific root-cause reason
  // AND MUST NOT echo a redundant CMD_ESTOP back (anti-echo check!).
  CS fault_st = make_status(CS::MODE_ESTOP, 500, seq++, CS::ESTOP_COMPLIANCE_VELOCITY_LIMIT);
  fault_st.estop_joint = 2;
  fault_st.estop_value = 3.4;
  fault_st.estop_limit = 3.0;
  const auto fx_estop = sup.observe_controller(fault_st);
  EXPECT_EQ(fx_estop.ctc_cmd, CTC::Request::CMD_NONE);
  snap = sup.snapshot();
  EXPECT_EQ(snap.mode, S::MODE_ESTOP);
  EXPECT_TRUE(snap.estop_latched);
  EXPECT_EQ(snap.estop_reason, S::ESTOP_COMPLIANCE_VELOCITY_LIMIT);

  // Redundant manual CMD_ESTOP with WRONG epoch/revision must STILL be accepted AND
  // must preserve the specific root-cause ESTOP_COMPLIANCE_VELOCITY_LIMIT!
  SC::Request estop_req;
  estop_req.command = SC::Request::CMD_ESTOP;
  estop_req.expected_planner_epoch = 1;
  estop_req.expected_revision = 1;
  estop_req.reason = "SOFTWARE E-STOP PRESSED";
  auto estop_reply = sup.command(estop_req);
  EXPECT_TRUE(estop_reply.accepted);
  EXPECT_EQ(estop_reply.effects.ctc_cmd, CTC::Request::CMD_ESTOP);
  EXPECT_EQ(sup.snapshot().estop_reason, S::ESTOP_COMPLIANCE_VELOCITY_LIMIT);

  // Motion reservation must be strictly denied while ESTOP is latched.
  std::string why;
  EXPECT_FALSE(sup.reserve_motion("goal1", 0, 0, why));

  // Supervised recovery with ACK_REJECTED_SPEED re-settling exercise!
  SC::Request rec_req;
  rec_req.command = SC::Request::CMD_BEGIN_RECOVERY;
  auto rec_reply = sup.command(rec_req);
  ASSERT_TRUE(rec_reply.accepted);
  EXPECT_EQ(sup.snapshot().mode, S::MODE_RECOVERING);

  auto fx_clear = settle_until(
    sup, CS::MODE_ESTOP, 500, seq,
    [](const Supervisor::State &, const Supervisor::Effects & fx) {
      return fx.ctc_cmd == CTC::Request::CMD_CLEAR_ESTOP;
    },
    CS::ESTOP_COMPLIANCE_VELOCITY_LIMIT);
  EXPECT_EQ(fx_clear.ctc_cmd, CTC::Request::CMD_CLEAR_ESTOP);

  // Simulate CTC rejecting CMD_CLEAR_ESTOP with ACK_REJECTED_SPEED -> must stay RECOVERING
  // and re-enter waiting_for_settle rather than faulting!
  sup.on_controller_command_ack(
    CTC::Request::CMD_CLEAR_ESTOP, false, CTC::Response::ACK_REJECTED_SPEED,
    CS::MODE_ESTOP, "still moving");
  EXPECT_EQ(sup.snapshot().mode, S::MODE_RECOVERING);
  EXPECT_TRUE(sup.snapshot().waiting_for_settle);

  // Re-settle -> watchdog issues CMD_CLEAR_ESTOP again!
  fx_clear = settle_until(
    sup, CS::MODE_ESTOP, 500, seq,
    [](const Supervisor::State &, const Supervisor::Effects & fx) {
      return fx.ctc_cmd == CTC::Request::CMD_CLEAR_ESTOP;
    },
    CS::ESTOP_COMPLIANCE_VELOCITY_LIMIT);
  EXPECT_EQ(fx_clear.ctc_cmd, CTC::Request::CMD_CLEAR_ESTOP);

  // Controller transitions to NORMAL -> RECOVERY_SETTLING -> settles -> MODE_NORMAL.
  sup.observe_controller(make_status(CS::MODE_NORMAL, 500, seq++));
  EXPECT_EQ(sup.snapshot().recovery_phase, S::RECOVERY_SETTLING);
  settle_until(
    sup, CS::MODE_NORMAL, 500, seq,
    [](const Supervisor::State & st, const Supervisor::Effects &) {
      return st.mode == S::MODE_NORMAL;
    });
  snap = sup.snapshot();
  EXPECT_EQ(snap.mode, S::MODE_NORMAL);
  EXPECT_FALSE(snap.estop_latched);
  EXPECT_TRUE(snap.motion_allowed);
}

// ---------------------------------------------------------------------------
// 2. Compliance Lifecycle, ACK_OUTCOME_UNKNOWN Grace Rollback, Payload
//    Reconciliation & SysID Interlock, Cancel vs Soft-Fault & Heartbeat Watchdogs
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, ComplianceUnknownAckPayloadCancelAndWatchdogs)
{
  Supervisor sup;
  uint64_t seq = 1;
  sup.observe_controller(make_status(CS::MODE_NORMAL, 700, seq++));
  sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
  ASSERT_EQ(sup.snapshot().mode, S::MODE_NORMAL);

  // Immediate compliance entry before 300 ms settling must be rejected.
  SC::Request comp;
  comp.command = SC::Request::CMD_JOINT_IMPEDANCE;
  EXPECT_FALSE(sup.command(comp).accepted);

  // After 300 ms stationary settling, compliance entry succeeds -> MODE_COMPLIANCE_SWITCHING.
  pump_stationary_ms(sup, CS::MODE_NORMAL, 700, seq, 340);
  auto rep = sup.command(comp);
  ASSERT_TRUE(rep.accepted);
  EXPECT_EQ(rep.effects.ctc_cmd, CTC::Request::CMD_ENTER_JOINT_IMPEDANCE);
  EXPECT_EQ(sup.snapshot().mode, S::MODE_COMPLIANCE_SWITCHING);

  // A) Definitive rejection (ACK_RT_TIMEOUT) rolls back immediately to observed MODE_NORMAL.
  sup.on_controller_command_ack(
    CTC::Request::CMD_ENTER_JOINT_IMPEDANCE, false,
    CTC::Response::ACK_RT_TIMEOUT, CS::MODE_NORMAL, "withdrawn", false, 1);
  EXPECT_EQ(sup.snapshot().mode, S::MODE_NORMAL);

  // B) ACK_OUTCOME_UNKNOWN keeps MODE_COMPLIANCE_SWITCHING during 1.5 s grace, then rolls back!
  pump_stationary_ms(sup, CS::MODE_NORMAL, 700, seq, 340);
  ASSERT_TRUE(sup.command(comp).accepted);
  ASSERT_EQ(sup.snapshot().mode, S::MODE_COMPLIANCE_SWITCHING);
  sup.on_controller_command_ack(
    CTC::Request::CMD_ENTER_JOINT_IMPEDANCE, false,
    CTC::Response::ACK_OUTCOME_UNKNOWN, CS::MODE_NORMAL, "unknown", true, 2);
  EXPECT_EQ(sup.snapshot().mode, S::MODE_COMPLIANCE_SWITCHING);
  settle_until(
    sup, CS::MODE_NORMAL, 700, seq,
    [](const Supervisor::State & st, const Supervisor::Effects &) {
      return st.mode == S::MODE_NORMAL;
    },
    CS::ESTOP_NONE, 2500);
  EXPECT_EQ(sup.snapshot().mode, S::MODE_NORMAL);

  // C) Full compliance entry -> live CMD_UPDATE_COMPLIANCE -> CMD_EXIT_COMPLIANCE -> NORMAL.
  pump_stationary_ms(sup, CS::MODE_NORMAL, 700, seq, 340);
  ASSERT_TRUE(sup.command(comp).accepted);
  sup.observe_controller(make_status(CS::MODE_JOINT_IMPEDANCE, 700, seq++));
  EXPECT_EQ(sup.snapshot().mode, S::MODE_JOINT_IMPEDANCE);

  SC::Request upd;
  upd.command = SC::Request::CMD_UPDATE_COMPLIANCE;
  upd.compliance.joint_stiffness = 35.0;
  upd.compliance.joint_damping = 4.0;
  auto upd_rep = sup.command(upd);
  ASSERT_TRUE(upd_rep.accepted);
  EXPECT_EQ(upd_rep.effects.ctc_cmd, CTC::Request::CMD_UPDATE_COMPLIANCE_SETTINGS);

  SC::Request exit_c;
  exit_c.command = SC::Request::CMD_EXIT_COMPLIANCE;
  auto exit_rep = sup.command(exit_c);
  ASSERT_TRUE(exit_rep.accepted);
  EXPECT_EQ(exit_rep.effects.ctc_cmd, CTC::Request::CMD_ENTER_NORMAL);
  EXPECT_EQ(sup.snapshot().mode, S::MODE_COMPLIANCE_SWITCHING);
  sup.observe_controller(make_status(CS::MODE_NORMAL, 700, seq++));
  EXPECT_EQ(sup.snapshot().mode, S::MODE_NORMAL);

  // D) CMD_SET_PAYLOAD unknown-outcome telemetry reconciliation & SysID nonzero-payload block!
  SC::Request set_pay;
  set_pay.command = SC::Request::CMD_SET_PAYLOAD;
  set_pay.payload_mass = 0.30;
  set_pay.payload_com_tcp = {0.0, 0.0, 0.02};
  ASSERT_TRUE(sup.command(set_pay).accepted);
  sup.on_controller_command_ack(
    CTC::Request::CMD_SET_PAYLOAD, false, CTC::Response::ACK_OUTCOME_UNKNOWN,
    CS::MODE_NORMAL, "timeout", true, 42);
  CS st_pay = make_status(CS::MODE_NORMAL, 700, seq++);
  st_pay.last_cmd_seq = 42;
  st_pay.last_cmd_code = CTC::Request::CMD_SET_PAYLOAD;
  st_pay.last_cmd_result = CS::ACK_APPLIED;
  st_pay.payload_mass = 0.30;
  st_pay.payload_com_tcp = {0.0, 0.0, 0.02};
  sup.observe_controller(st_pay);
  EXPECT_NE(sup.snapshot().detail.find("confirmed via ControllerStatus"), std::string::npos);

  // CMD_BEGIN_SYSID MUST be rejected when payload_mass > 0!
  SC::Request begin_sysid;
  begin_sysid.command = SC::Request::CMD_BEGIN_SYSID;
  auto blocked_sysid = sup.command(begin_sysid);
  EXPECT_FALSE(blocked_sysid.accepted);
  EXPECT_NE(blocked_sysid.message.find("payload"), std::string::npos);

  // Reset observed payload to 0 kg.
  CS st_zero_pay = make_status(CS::MODE_NORMAL, 700, seq++);
  st_zero_pay.payload_mass = 0.0;
  sup.observe_controller(st_zero_pay);
  sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());

  // E) User cancel stays MODE_NORMAL (not SOFT_FAULT); genuine failure enters SOFT_FAULT.
  std::string why;
  ASSERT_TRUE(sup.reserve_motion("g_cancel", 0, 0, why)) << why;
  ASSERT_TRUE(sup.change_motion_phase("g_cancel", S::MOTION_WAITING_CTC));
  ASSERT_TRUE(sup.change_motion_phase("g_cancel", S::MOTION_EXECUTING));
  ASSERT_TRUE(sup.request_cancel("g_cancel"));
  EXPECT_EQ(sup.snapshot().motion_phase, S::MOTION_CANCELING);
  sup.finish_motion("g_cancel", false, Action::Result::ERR_CANCELLED, "user canceled");
  EXPECT_EQ(sup.snapshot().mode, S::MODE_NORMAL);

  ASSERT_TRUE(sup.reserve_motion("g_fail", 0, 0, why)) << why;
  ASSERT_TRUE(sup.change_motion_phase("g_fail", S::MOTION_WAITING_CTC));
  ASSERT_TRUE(sup.change_motion_phase("g_fail", S::MOTION_EXECUTING));
  sup.finish_motion("g_fail", false, Action::Result::ERR_NO_IK_SOLUTION, "IK failed");
  EXPECT_EQ(sup.snapshot().mode, S::MODE_SOFT_FAULT);

  SC::Request ack_sf;
  ack_sf.command = SC::Request::CMD_ACK_SOFT_FAULT;
  ASSERT_TRUE(sup.command(ack_sf).accepted);
  EXPECT_EQ(sup.snapshot().mode, S::MODE_NORMAL);

  // F) Heartbeat expiry watchdogs: joint stale (> 100 ms) & controller stale (> 250 ms + hint).
  {
    Supervisor wd_sup;
    uint64_t wd_seq = 1;
    wd_sup.observe_controller(make_status(CS::MODE_NORMAL, 800, wd_seq++));
    wd_sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    ASSERT_EQ(wd_sup.snapshot().mode, S::MODE_NORMAL);

    std::this_thread::sleep_for(std::chrono::milliseconds(130));
    wd_sup.observe_controller(make_status(CS::MODE_NORMAL, 800, wd_seq++));  // keep ctrl fresh
    const auto fx_j = wd_sup.watchdog();
    EXPECT_EQ(fx_j.ctc_cmd, CTC::Request::CMD_ESTOP);
    EXPECT_EQ(wd_sup.snapshot().mode, S::MODE_ESTOP);

    Supervisor wd_sup2;
    uint64_t wd_seq2 = 1;
    wd_sup2.observe_controller(make_status(CS::MODE_NORMAL, 801, wd_seq2++));
    wd_sup2.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    // Let controller status expire (> 250 ms) while keeping joint_states fresh.
    for (int k = 0; k < 10; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      wd_sup2.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    }
    const auto fx_c = wd_sup2.watchdog();
    EXPECT_EQ(fx_c.ctc_cmd, CTC::Request::CMD_ESTOP);
    EXPECT_EQ(wd_sup2.snapshot().mode, S::MODE_ESTOP);
    EXPECT_NE(wd_sup2.snapshot().detail.find("Reactivate"), std::string::npos);
  }
}

// ---------------------------------------------------------------------------
// 3. Full 10-Phase SysID FSM (Happy Path, Failed Estimation, Abort & Mid-Op Epoch Change)
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, FullTenPhaseSysIdFsmFailedCalcAbortAndEpochChange)
{
  auto run_sysid_cycle = [](bool fail_estimation) {
    Supervisor sup;
    uint64_t seq = 1;
    const uint64_t epoch = 900;
    sup.observe_controller(make_status(CS::MODE_NORMAL, epoch, seq++));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    ASSERT_EQ(sup.snapshot().mode, S::MODE_NORMAL);

    SC::Request begin_req;
    begin_req.command = SC::Request::CMD_BEGIN_SYSID;
    auto rep = sup.command(begin_req);
    ASSERT_TRUE(rep.accepted);
    const uint64_t sid = rep.session_id;
    ASSERT_NE(sid, 0ULL);
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_PRE_ALIGN);

    // Premature reservation denied during waiting_for_settle.
    std::string why;
    EXPECT_FALSE(sup.reserve_motion("premature", 1, sid, why));
    settle_until(
      sup, CS::MODE_NORMAL, epoch, seq,
      [](const Supervisor::State & st, const Supervisor::Effects &) {
        return !st.waiting_for_settle;
      });
    EXPECT_FALSE(sup.reserve_motion("bad_sess", 1, sid + 1, why));
    EXPECT_FALSE(sup.reserve_motion("norm_blocked", 0, 0, why));
    ASSERT_TRUE(sup.reserve_motion("pre_align", 1, sid, why)) << why;
    ASSERT_TRUE(sup.change_motion_phase("pre_align", S::MOTION_WAITING_CTC));
    ASSERT_TRUE(sup.change_motion_phase("pre_align", S::MOTION_EXECUTING));
    sup.finish_motion("pre_align", true, 1, "aligned");
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_WAIT_CONTROLLER_MODE);

    // Settle -> CMD_ENTER_SYSID.
    auto fx_sys = settle_until(
      sup, CS::MODE_NORMAL, epoch, seq,
      [](const Supervisor::State &, const Supervisor::Effects & fx) {
        return fx.ctc_cmd == CTC::Request::CMD_ENTER_SYSID;
      });
    EXPECT_EQ(fx_sys.ctc_cmd, CTC::Request::CMD_ENTER_SYSID);

    // Controller enters MODE_SYSID -> SYSID_READY_FOR_EXCITATION -> settle.
    sup.observe_controller(make_status(CS::MODE_SYSID, epoch, seq++));
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_READY_FOR_EXCITATION);
    settle_until(
      sup, CS::MODE_SYSID, epoch, seq,
      [](const Supervisor::State & st, const Supervisor::Effects &) {
        return !st.waiting_for_settle;
      });

    // Validate -> reject/retry via end_excitation_validation -> validate -> reserve_excitation!
    ASSERT_TRUE(sup.begin_excitation_validation(sid, why)) << why;
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_VALIDATING);
    sup.end_excitation_validation(sid);
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_READY_FOR_EXCITATION);

    ASSERT_TRUE(sup.begin_excitation_validation(sid, why)) << why;
    std::string exc_key;
    ASSERT_TRUE(sup.reserve_excitation(sid, exc_key, why)) << why;
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_EXCITING);
    builtin_interfaces::msg::Time t0;
    t0.sec = 10;
    sup.observe_excitation_start(exc_key, t0);
    EXPECT_EQ(sup.snapshot().excitation_start.sec, 10);
    ASSERT_TRUE(sup.change_motion_phase(exc_key, S::MOTION_EXECUTING));
    sup.finish_motion(exc_key, true, 1, "excitation done");
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_CALCULATING);

    // Calculation done OR failed -> SYSID_POST_ALIGN -> settle -> align.
    SC::Request calc_req;
    calc_req.command = fail_estimation
      ? SC::Request::CMD_SYSID_CALCULATION_FAILED
      : SC::Request::CMD_SYSID_CALCULATION_DONE;
    calc_req.session_id = sid;
    calc_req.reason = fail_estimation ? "ill-conditioned regressor" : "ok";
    ASSERT_TRUE(sup.command(calc_req).accepted);
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_POST_ALIGN);

    settle_until(
      sup, CS::MODE_SYSID, epoch, seq,
      [](const Supervisor::State & st, const Supervisor::Effects &) {
        return !st.waiting_for_settle;
      });
    ASSERT_TRUE(sup.reserve_motion("post_align", 1, sid, why)) << why;
    sup.finish_motion("post_align", true, 1, "post aligned");
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_WAIT_NORMAL_MODE);

    // Settle -> CMD_ENTER_NORMAL -> observe NORMAL -> SYSID_RETURN_ALIGN -> settle -> return.
    auto fx_norm = settle_until(
      sup, CS::MODE_SYSID, epoch, seq,
      [](const Supervisor::State &, const Supervisor::Effects & fx) {
        return fx.ctc_cmd == CTC::Request::CMD_ENTER_NORMAL;
      });
    EXPECT_EQ(fx_norm.ctc_cmd, CTC::Request::CMD_ENTER_NORMAL);

    sup.observe_controller(make_status(CS::MODE_NORMAL, epoch, seq++));
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_RETURN_ALIGN);
    settle_until(
      sup, CS::MODE_NORMAL, epoch, seq,
      [](const Supervisor::State & st, const Supervisor::Effects &) {
        return !st.waiting_for_settle;
      });
    ASSERT_TRUE(sup.reserve_motion("ret_align", 1, sid, why)) << why;
    sup.finish_motion("ret_align", true, 1, "returned");
    EXPECT_EQ(sup.snapshot().sysid_phase, S::SYSID_COMPLETING);

    // Final settle completes SysID back to MODE_NORMAL with exact terminal error code!
    settle_until(
      sup, CS::MODE_NORMAL, epoch, seq,
      [](const Supervisor::State & st, const Supervisor::Effects &) {
        return st.mode == S::MODE_NORMAL;
      });
    const auto final_snap = sup.snapshot();
    EXPECT_EQ(final_snap.mode, S::MODE_NORMAL);
    EXPECT_EQ(final_snap.sysid_phase, S::SYSID_NONE);
    EXPECT_EQ(final_snap.last_error_code, fail_estimation ? S::ERROR_SYSID_ESTIMATION : 1);
  };

  run_sysid_cycle(false);
  run_sysid_cycle(true);

  // CMD_ABORT_SYSID & mid-operation controller epoch change.
  {
    Supervisor sup;
    uint64_t seq = 1;
    sup.observe_controller(make_status(CS::MODE_NORMAL, 950, seq++));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    SC::Request begin_req;
    begin_req.command = SC::Request::CMD_BEGIN_SYSID;
    const uint64_t sid = sup.command(begin_req).session_id;
    ASSERT_NE(sid, 0ULL);

    SC::Request bad_abort;
    bad_abort.command = SC::Request::CMD_ABORT_SYSID;
    bad_abort.session_id = sid + 1;
    EXPECT_FALSE(sup.command(bad_abort).accepted);

    SC::Request abort_req;
    abort_req.command = SC::Request::CMD_ABORT_SYSID;
    abort_req.session_id = sid;
    abort_req.reason = "operator abort";
    auto ab_rep = sup.command(abort_req);
    EXPECT_TRUE(ab_rep.accepted);
    EXPECT_EQ(ab_rep.effects.ctc_cmd, CTC::Request::CMD_ESTOP);
    EXPECT_EQ(sup.snapshot().mode, S::MODE_ESTOP);
  }
  {
    Supervisor sup;
    uint64_t seq = 1;
    sup.observe_controller(make_status(CS::MODE_NORMAL, 960, seq++));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    std::string why;
    ASSERT_TRUE(sup.reserve_motion("active_g", 0, 0, why));
    // Controller epoch changes mid-motion -> cancels active motion & latches ESTOP (no echo!).
    const auto fx = sup.observe_controller(make_status(CS::MODE_ESTOP, 961, 1, CS::ESTOP_EXTERNAL));
    EXPECT_TRUE(fx.cancel_active);
    EXPECT_EQ(fx.cancel_key, "active_g");
    EXPECT_EQ(fx.ctc_cmd, CTC::Request::CMD_NONE);
    EXPECT_EQ(sup.snapshot().mode, S::MODE_ESTOP);
  }
}

// ---------------------------------------------------------------------------
// 4. MotionPlanner: All 4 Primitives (MoveJ/P/L/C), Zero-Distance Hold,
//    verify_trajectory() & Complete Error-Code Mapping
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, MotionPlannerAllPrimitivesVerifyAndErrorCodeMapping)
{
  lite6_kinematics::KinematicsEngine engine;
  const auto desc = ament_index_cpp::get_package_share_directory("lite6_description");
  const auto kin = ament_index_cpp::get_package_share_directory("lite6_kinematics");
  ASSERT_TRUE(engine.load_ik_config(kin + "/config/ik_config.yaml"));
  ASSERT_TRUE(engine.init_robot_model(desc + "/urdf/lite6_arm.urdf", kin + "/config/lite6.srdf"));
  ASSERT_TRUE(engine.load_limits(kin + "/config/kinematic_limits.yaml"));

  MotionPlanner planner(engine);
  const MotionPlanner::InitialState ready{{0.0, 0.35, 1.0, 0.0, 0.65, 0.0}, {0, 0, 0, 0, 0, 0}};
  const Eigen::Matrix4d T_ready = engine.forward_pose(ready.q);
  const Eigen::Quaterniond q_ready(T_ready.topLeftCorner<3, 3>());
  geometry_msgs::msg::Pose p_ready;
  p_ready.position.x = T_ready(0, 3);
  p_ready.position.y = T_ready(1, 3);
  p_ready.position.z = T_ready(2, 3);
  p_ready.orientation.x = q_ready.x();
  p_ready.orientation.y = q_ready.y();
  p_ready.orientation.z = q_ready.z();
  p_ready.orientation.w = q_ready.w();

  // A) Positive planning across MOVEJ, MOVEP, MOVEL, MOVEC & zero-distance MoveL hold.
  Action::Goal gj;
  gj.command_type = Action::Goal::MOVEJ;
  gj.joint_target = {0.2, 0.35, 1.0, 0.0, 0.65, 0.0};
  gj.velocity_scale = 0.8;
  gj.acceleration_scale = 0.8;
  const auto traj_j = planner.plan(gj, ready, []() { return false; });
  ASSERT_GT(traj_j.points.size(), 10u);
  EXPECT_NO_THROW(planner.verify_trajectory(traj_j, true, []() { return false; }));

  Action::Goal gp;
  gp.command_type = Action::Goal::MOVEP;
  gp.pose_target = make_ros_pose(0.24, 0.08, 0.24, M_PI, 0.0, 0.0);
  gp.velocity_scale = 0.7;
  gp.acceleration_scale = 0.7;
  ASSERT_GT(planner.plan(gp, ready, []() { return false; }).points.size(), 10u);

  Action::Goal gl = gp;
  gl.command_type = Action::Goal::MOVEL;
  ASSERT_GT(planner.plan(gl, ready, []() { return false; }).points.size(), 10u);

  // Zero-distance MoveL holds current joints cleanly without error.
  Action::Goal gl_zero = gl;
  gl_zero.pose_target = p_ready;
  ASSERT_GE(planner.plan(gl_zero, ready, []() { return false; }).points.size(), 2u);

  Action::Goal gc;
  gc.command_type = Action::Goal::MOVEC;
  gc.pose_aux = p_ready;
  gc.pose_aux.position.x += 0.04;
  gc.pose_aux.position.y += 0.05;
  gc.pose_target = p_ready;
  gc.pose_target.position.y += 0.10;
  gc.velocity_scale = 0.6;
  gc.acceleration_scale = 0.6;
  ASSERT_GT(planner.plan(gc, ready, []() { return false; }).points.size(), 10u);

  // B) verify_trajectory rejects colliding trajectory with ERR_LIMIT_VIOLATION.
  auto bad_traj = traj_j;
  bad_traj.points[bad_traj.points.size() / 2].positions = {0.0, 1.45, 0.2, 0.0, 0.2, 0.0};
  try {
    planner.verify_trajectory(bad_traj, false, []() { return false; });
    FAIL() << "Expected ERR_LIMIT_VIOLATION";
  } catch (const MotionError & e) {
    EXPECT_EQ(e.code, Action::Result::ERR_LIMIT_VIOLATION);
  }

  // C) Full error-code mapping suite.
  auto expect_plan_err = [&](
    const Action::Goal & goal,
    const MotionPlanner::InitialState & init,
    int32_t expected_code,
    MotionPlanner::Cancellation cancel = []() { return false; })
  {
    try {
      (void)planner.plan(goal, init, cancel);
      FAIL() << "Expected MotionError code " << expected_code;
    } catch (const MotionError & e) {
      EXPECT_EQ(e.code, expected_code) << e.what();
    }
  };

  // Scale out of [0.01, 1.0] -> ERR_INVALID_INPUT.
  {
    auto g = gj;
    g.velocity_scale = 1.5;
    expect_plan_err(g, ready, Action::Result::ERR_INVALID_INPUT);
  }
  // Unsupported command_type -> ERR_INVALID_INPUT.
  {
    auto g = gj;
    g.command_type = 99;
    expect_plan_err(g, ready, Action::Result::ERR_INVALID_INPUT);
  }
  // Non-stationary initial velocity (> 0.02 rad/s) -> ERR_NOT_READY.
  {
    auto moving = ready;
    moving.dq[0] = 0.15;
    expect_plan_err(gj, moving, Action::Result::ERR_NOT_READY);
  }
  // Colliding target -> ERR_LIMIT_VIOLATION.
  {
    auto g = gj;
    g.joint_target = {0.0, 1.45, 0.2, 0.0, 0.2, 0.0};
    expect_plan_err(g, ready, Action::Result::ERR_LIMIT_VIOLATION);
  }
  // Unnormalized quaternion -> ERR_INVALID_INPUT.
  {
    auto g = gl;
    g.pose_target.orientation.w = 0.0;
    g.pose_target.orientation.x = 0.0;
    g.pose_target.orientation.y = 0.0;
    g.pose_target.orientation.z = 0.0;
    expect_plan_err(g, ready, Action::Result::ERR_INVALID_INPUT);
  }
  // Unreachable MoveL -> ERR_NO_IK_SOLUTION.
  {
    auto g = gl;
    g.pose_target = make_ros_pose(3.0, 0.0, 0.5, M_PI, 0.0, 0.0);
    expect_plan_err(g, ready, Action::Result::ERR_NO_IK_SOLUTION);
  }
  // MoveL from singular wrist pose (q5 = 0) -> ERR_SINGULARITY.
  {
    const MotionPlanner::InitialState singular_start{{0.0, 0.35, 1.0, 0.0, 0.0, 0.0}, {0, 0, 0, 0, 0, 0}};
    auto g = gl;
    g.pose_target = make_ros_pose(0.24, 0.08, 0.24, M_PI, 0.0, 0.0);
    expect_plan_err(g, singular_start, Action::Result::ERR_SINGULARITY);
  }
  // Cancellation -> ERR_CANCELLED.
  expect_plan_err(gj, ready, Action::Result::ERR_CANCELLED, []() { return true; });
}

// ---------------------------------------------------------------------------
// Shared helpers for the focused supervisor contract tests below.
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

SC::Request make_request(uint8_t command, uint64_t session_id = 0)
{
  SC::Request request;
  request.command = command;
  request.session_id = session_id;
  return request;
}

// Boots to MODE_NORMAL with fresh, stationary observations.
void boot_normal(Supervisor & sup, uint64_t epoch, uint64_t & seq)
{
  sup.observe_controller(make_status(CS::MODE_NORMAL, epoch, seq++));
  sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
  ASSERT_EQ(sup.snapshot().mode, S::MODE_NORMAL);
}

// NORMAL -> stationary settle -> compliance command -> controller acknowledgement.
void enter_compliance(
  Supervisor & sup, uint64_t epoch, uint64_t & seq, uint8_t command, uint8_t ctc_mode,
  uint8_t expected_mode)
{
  pump_stationary_ms(sup, CS::MODE_NORMAL, epoch, seq, 340);
  const auto reply = sup.command(make_request(command));
  ASSERT_TRUE(reply.accepted) << reply.message;
  ASSERT_EQ(sup.snapshot().mode, S::MODE_COMPLIANCE_SWITCHING);
  sup.observe_controller(make_status(ctc_mode, epoch, seq++));
  ASSERT_EQ(sup.snapshot().mode, expected_mode);
}

// Observes a controller E-STOP with fixed diagnostic values on joint index 2 ("joint3").
CS make_estop_status(uint8_t reason, uint64_t epoch, uint64_t seq, int8_t joint = 2)
{
  CS status = make_status(CS::MODE_ESTOP, epoch, seq, reason);
  status.estop_joint = joint;
  status.estop_value = 2.25;
  status.estop_limit = 2.0;
  return status;
}

// ---------------------------------------------------------------------------
// 5. Controller E-STOP Root-Cause Mapping & Operator Diagnostics for Every Reason,
//    Active-Mode Labels, Joint-Label Fallback and Anti-Echo
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, ControllerEstopDiagnosticsDescribeEveryReasonWithoutEcho)
{
  struct Case
  {
    uint8_t ctc_reason;
    uint8_t supervisor_reason;
    std::vector<std::string> fragments;
  };
  const std::vector<Case> cases = {
    {CS::ESTOP_COMPLIANCE_POSITION_LIMIT, S::ESTOP_COMPLIANCE_POSITION_LIMIT,
      {"Compliance E-STOP: joint3 position limit exceeded (2.250 rad vs limit 2.000 rad)",
        "joint3 reached 2.250 rad (128.9 deg)", "travel limit of 2.000 rad (114.6 deg)",
        "press RESET FAULT"}},
    {CS::ESTOP_COMPLIANCE_VELOCITY_LIMIT, S::ESTOP_COMPLIANCE_VELOCITY_LIMIT,
      {"Compliance E-STOP: joint3 velocity limit exceeded (2.25 rad/s > 2.00 rad/s)",
        "speed reached 2.250 rad/s (128.9 deg/s)"}},
    {CS::ESTOP_COMPLIANCE_SATURATION, S::ESTOP_COMPLIANCE_SATURATION,
      {"Compliance E-STOP: joint3 sustained torque saturation (2.25 s > 2.00 s)",
        "stayed saturated for 2.25 s, exceeding the 2.00 s timeout"}},
    {CS::ESTOP_COMPLIANCE_STOPPING_TIMEOUT, S::ESTOP_CONTROLLER_FAULT,
      {"Compliance E-STOP: transition braking timed out (2.25 s >= 2.00 s)",
        "prevented safe settling during compliance exit"}},
    {CS::ESTOP_TRAJECTORY_PATH_POSITION, S::ESTOP_TRAJECTORY,
      {"CTC E-STOP: joint3 path position error exceeded (2.250 rad > 2.000 rad)"}},
    {CS::ESTOP_TRAJECTORY_PATH_VELOCITY, S::ESTOP_TRAJECTORY,
      {"CTC E-STOP: joint3 path velocity error exceeded (2.250 rad/s > 2.000 rad/s)"}},
    {CS::ESTOP_TRAJECTORY_SATURATION, S::ESTOP_TRAJECTORY,
      {"CTC E-STOP: joint3 continuous effort saturation (2.25 s >= 2.00 s)"}},
    {CS::ESTOP_TRAJECTORY_GOAL_TIMEOUT, S::ESTOP_TRAJECTORY,
      {"CTC E-STOP: goal settling deadline exceeded"}},
    {CS::ESTOP_TRAJECTORY_MODE_CHANGED, S::ESTOP_TRAJECTORY,
      {"CTC E-STOP: controller mode changed during trajectory execution"}},
    {CS::ESTOP_INVALID_STATE, S::ESTOP_CONTROLLER_FAULT,
      {"CTC E-STOP: non-finite joint state feedback"}},
    {CS::ESTOP_INVALID_COMMAND, S::ESTOP_CONTROLLER_FAULT,
      {"CTC E-STOP: non-finite torque command"}},
    {CS::ESTOP_COMMAND_WRITE, S::ESTOP_CONTROLLER_FAULT,
      {"CTC E-STOP: hardware effort command write failed"}},
    {CS::ESTOP_CONTROL_EXCEPTION, S::ESTOP_CONTROLLER_FAULT,
      {"CTC E-STOP: exception in real-time control update"}},
    {CS::ESTOP_EXTERNAL, S::ESTOP_CONTROLLER_FAULT,
      {"CTC reported E-STOP", "without a specific safety code"}},
    {CS::ESTOP_IMPEDANCE_TRAJECTORY_DEVIATION, S::ESTOP_CONTROLLER_FAULT,
      {"CTC reported E-STOP"}},
  };
  for (const auto & tc : cases) {
    SCOPED_TRACE("ctc_reason=" + std::to_string(tc.ctc_reason));
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 900, seq));
    const auto fx = sup.observe_controller(make_estop_status(tc.ctc_reason, 900, seq++));
    // The controller already latched: echoing CMD_ESTOP back would be redundant.
    EXPECT_EQ(fx.ctc_cmd, CTC::Request::CMD_NONE);
    const auto snap = sup.snapshot();
    EXPECT_EQ(snap.mode, S::MODE_ESTOP);
    EXPECT_TRUE(snap.estop_latched);
    EXPECT_FALSE(snap.motion_allowed);
    EXPECT_EQ(snap.estop_reason, tc.supervisor_reason);
    EXPECT_EQ(snap.last_error_code, -7);
    EXPECT_TRUE(HasFragment(snap.detail, "Active mode: NORMAL"));
    for (const auto & fragment : tc.fragments) {
      EXPECT_TRUE(HasFragment(snap.detail, fragment));
    }
  }

  // Joint indices outside 0..5 fall back to a generic label instead of a bogus joint name.
  for (const int8_t joint : {int8_t{-1}, int8_t{6}}) {
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 901, seq));
    sup.observe_controller(make_estop_status(CS::ESTOP_TRAJECTORY_PATH_POSITION, 901, seq++, joint));
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, "CTC E-STOP: arm joint path position error"));
  }

  // The supervisor mode that was active when the controller latched is named in the report.
  struct ModeCase
  {
    uint8_t command;
    uint8_t ctc_mode;
    uint8_t supervisor_mode;
    const char * label;
  };
  for (const auto & mc : {
      ModeCase{SC::Request::CMD_JOINT_IMPEDANCE, CS::MODE_JOINT_IMPEDANCE,
        S::MODE_JOINT_IMPEDANCE, "Active mode: Joint-space impedance"},
      ModeCase{SC::Request::CMD_CARTESIAN_IMPEDANCE, CS::MODE_CARTESIAN_IMPEDANCE,
        S::MODE_CARTESIAN_IMPEDANCE, "Active mode: Cartesian-space impedance"},
      ModeCase{SC::Request::CMD_TEACH, CS::MODE_TEACH, S::MODE_TEACH,
        "Active mode: Drag teaching"}})
  {
    SCOPED_TRACE(mc.label);
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 902, seq));
    ASSERT_NO_FATAL_FAILURE(
      enter_compliance(sup, 902, seq, mc.command, mc.ctc_mode, mc.supervisor_mode));
    sup.observe_controller(make_estop_status(CS::ESTOP_COMPLIANCE_POSITION_LIMIT, 902, seq++));
    EXPECT_EQ(sup.snapshot().mode, S::MODE_ESTOP);
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, mc.label));
  }
  {
    // Latched while the compliance switch was still waiting for its acknowledgement.
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 903, seq));
    pump_stationary_ms(sup, CS::MODE_NORMAL, 903, seq, 340);
    ASSERT_TRUE(sup.command(make_request(SC::Request::CMD_TEACH)).accepted);
    sup.observe_controller(make_estop_status(CS::ESTOP_COMPLIANCE_SATURATION, 903, seq++));
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, "Active mode: Compliance mode transition"));
  }
  {
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 904, seq));
    ASSERT_TRUE(sup.command(make_request(SC::Request::CMD_BEGIN_SYSID)).accepted);
    const auto fx = sup.observe_controller(
      make_estop_status(CS::ESTOP_TRAJECTORY_PATH_VELOCITY, 904, seq++));
    EXPECT_EQ(fx.ctc_cmd, CTC::Request::CMD_NONE);
    const auto snap = sup.snapshot();
    EXPECT_EQ(snap.mode, S::MODE_ESTOP);
    EXPECT_EQ(snap.sysid_phase, S::SYSID_NONE);
    EXPECT_EQ(snap.session_id, 0ULL);
    EXPECT_TRUE(HasFragment(snap.detail, "Active mode: Friction Identification"));
  }
}

// ---------------------------------------------------------------------------
// 6. Command Precondition Matrix: Every Rejection Is Explicit and Side-Effect Free
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, CommandPreconditionsRejectWithoutSideEffects)
{
  Supervisor sup;
  uint64_t seq = 1;
  ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1100, seq));

  // A rejected command must not advance the revision, change the mode or emit effects.
  auto expect_rejected = [&](const SC::Request & request, const std::string & fragment) {
    const auto before = sup.snapshot();
    const auto reply = sup.command(request);
    EXPECT_FALSE(reply.accepted) << "command=" << static_cast<int>(request.command);
    EXPECT_TRUE(HasFragment(reply.message, fragment));
    EXPECT_EQ(reply.effects.ctc_cmd, CTC::Request::CMD_NONE);
    EXPECT_FALSE(reply.effects.cancel_active);
    EXPECT_EQ(reply.revision, before.revision);
    EXPECT_EQ(reply.mode, before.mode);
    EXPECT_EQ(sup.snapshot().revision, before.revision);
    EXPECT_EQ(sup.snapshot().mode, before.mode);
  };

  expect_rejected(make_request(200), "Unknown supervisor event");
  expect_rejected(make_request(SC::Request::CMD_JOINT_IMPEDANCE, 5),
    "Compliance requires idle NORMAL/compliance mode and fresh feedback");
  expect_rejected(make_request(SC::Request::CMD_EXIT_COMPLIANCE),
    "Compliance requires idle NORMAL/compliance mode and fresh feedback");
  expect_rejected(make_request(SC::Request::CMD_UPDATE_COMPLIANCE),
    "Compliance update requires active idle compliance mode and fresh feedback");
  expect_rejected(make_request(SC::Request::CMD_ACK_SOFT_FAULT),
    "Cannot acknowledge while controller unhealthy or task running");
  expect_rejected(make_request(SC::Request::CMD_BEGIN_RECOVERY),
    "Recovery requires observed ESTOP, idle motion slot and fresh feedback");
  expect_rejected(make_request(SC::Request::CMD_SYSID_CALCULATION_DONE, 77),
    "Calculation-done event out of phase/session");
  expect_rejected(make_request(SC::Request::CMD_SYSID_CALCULATION_FAILED, 0),
    "Calculation-done event out of phase/session");
  expect_rejected(make_request(SC::Request::CMD_ABORT_SYSID, 77),
    "Invalid friction identification abort session");
  {
    auto payload = make_request(SC::Request::CMD_SET_PAYLOAD, 3);
    payload.payload_mass = 0.2;
    expect_rejected(payload, "Payload update requires idle non-identification state");
    for (const double mass : {-0.1, 0.61, std::numeric_limits<double>::quiet_NaN()}) {
      auto bad_mass = make_request(SC::Request::CMD_SET_PAYLOAD);
      bad_mass.payload_mass = mass;
      expect_rejected(bad_mass, "Payload parameters out of bounds");
    }
    auto bad_com = make_request(SC::Request::CMD_SET_PAYLOAD);
    bad_com.payload_mass = 0.2;
    bad_com.payload_com_tcp = {0.4, 0.0, 0.0};
    expect_rejected(bad_com, "Payload parameters out of bounds");
  }

  // Stationary, but with invalid gains.
  pump_stationary_ms(sup, CS::MODE_NORMAL, 1100, seq, 340);
  {
    auto bad_gains = make_request(SC::Request::CMD_CARTESIAN_IMPEDANCE);
    bad_gains.compliance.translation_stiffness = -1.0;
    expect_rejected(bad_gains, "Invalid compliance gains / sensitivity");
    auto nan_gains = make_request(SC::Request::CMD_TEACH);
    nan_gains.compliance.sensitivity = std::numeric_limits<double>::quiet_NaN();
    expect_rejected(nan_gains, "Invalid compliance gains / sensitivity");
  }

  // In compliance: re-entering the same mode only updates gains; invalid updates are rejected;
  // payload changes and friction identification are refused while a switch is pending.
  ASSERT_NO_FATAL_FAILURE(enter_compliance(
    sup, 1100, seq, SC::Request::CMD_JOINT_IMPEDANCE, CS::MODE_JOINT_IMPEDANCE,
    S::MODE_JOINT_IMPEDANCE));
  {
    auto same = make_request(SC::Request::CMD_JOINT_IMPEDANCE);
    same.compliance.joint_stiffness = 40.0;
    const auto reply = sup.command(same);
    ASSERT_TRUE(reply.accepted) << reply.message;
    EXPECT_EQ(reply.effects.ctc_cmd, CTC::Request::CMD_ENTER_JOINT_IMPEDANCE);
    EXPECT_TRUE(reply.effects.has_compliance);
    EXPECT_DOUBLE_EQ(reply.effects.compliance.joint_stiffness, 40.0);
    EXPECT_EQ(sup.snapshot().mode, S::MODE_JOINT_IMPEDANCE) << "Same-mode entry must not switch";
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, "Compliance settings accepted"));
  }
  {
    auto bad_update = make_request(SC::Request::CMD_UPDATE_COMPLIANCE);
    bad_update.compliance.joint_damping = std::numeric_limits<double>::infinity();
    expect_rejected(bad_update, "Invalid compliance gains / sensitivity");
    expect_rejected(make_request(SC::Request::CMD_BEGIN_SYSID),
      "Friction identification requires idle NORMAL mode and fresh observations");
  }
  {
    auto exit_req = make_request(SC::Request::CMD_EXIT_COMPLIANCE);
    ASSERT_TRUE(sup.command(exit_req).accepted);
    ASSERT_EQ(sup.snapshot().mode, S::MODE_COMPLIANCE_SWITCHING);
    auto payload = make_request(SC::Request::CMD_SET_PAYLOAD);
    payload.payload_mass = 0.1;
    expect_rejected(payload, "Payload update requires idle non-identification state");
    sup.observe_controller(make_status(CS::MODE_NORMAL, 1100, seq++));
    ASSERT_EQ(sup.snapshot().mode, S::MODE_NORMAL);
  }

  // A lost controller heartbeat makes recovery explain how to reactivate the controller.
  sup.observe_controller(make_estop_status(CS::ESTOP_EXTERNAL, 1100, seq++));
  ASSERT_EQ(sup.snapshot().mode, S::MODE_ESTOP);
  std::this_thread::sleep_for(std::chrono::milliseconds(280));
  sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
  EXPECT_FALSE(sup.controller_fresh());
  expect_rejected(make_request(SC::Request::CMD_BEGIN_RECOVERY),
    "Recovery requires fresh controller feedback.\n");
  expect_rejected(make_request(SC::Request::CMD_BEGIN_RECOVERY), "Reactivate it with");
}

// ---------------------------------------------------------------------------
// 7. Watchdog: Unexpected Controller Modes in Every Supervisor Mode Latch E-STOP,
//    E-STOP Re-Latching, Unauthorized SYSID and the Lost-Controller Hint Lifecycle
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, WatchdogLatchesEstopOnUnexpectedControllerModes)
{
  auto expect_watchdog_estop = [](Supervisor & sup, const std::string & fragment) {
    const auto fx = sup.watchdog();
    EXPECT_EQ(fx.ctc_cmd, CTC::Request::CMD_ESTOP);
    EXPECT_TRUE(HasFragment(fx.cmd_reason, fragment));
    EXPECT_EQ(sup.snapshot().mode, S::MODE_ESTOP);
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, fragment));
  };
  {
    SCOPED_TRACE("NORMAL with controller in TEACH");
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1200, seq));
    EXPECT_EQ(sup.observe_controller(make_status(CS::MODE_TEACH, 1200, seq++)).ctc_cmd,
      CTC::Request::CMD_NONE);
    EXPECT_EQ(sup.snapshot().mode, S::MODE_NORMAL);
    EXPECT_FALSE(sup.snapshot().motion_allowed);
    expect_watchdog_estop(sup, "Unexpected controller mode in NORMAL operation");
  }
  {
    SCOPED_TRACE("JOINT_IMPEDANCE with controller in NORMAL");
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1201, seq));
    ASSERT_NO_FATAL_FAILURE(enter_compliance(
      sup, 1201, seq, SC::Request::CMD_JOINT_IMPEDANCE, CS::MODE_JOINT_IMPEDANCE,
      S::MODE_JOINT_IMPEDANCE));
    sup.observe_controller(make_status(CS::MODE_NORMAL, 1201, seq++));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    expect_watchdog_estop(sup, "Unexpected controller mode in compliance operation");
  }
  {
    SCOPED_TRACE("SYSID pre-alignment with controller in SYSID");
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1202, seq));
    ASSERT_TRUE(sup.command(make_request(SC::Request::CMD_BEGIN_SYSID)).accepted);
    sup.observe_controller(make_status(CS::MODE_SYSID, 1202, seq++));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    expect_watchdog_estop(sup, "Unexpected CTC mode in friction identification phase");
  }
  {
    SCOPED_TRACE("Unauthorized SYSID in NORMAL");
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1203, seq));
    const auto fx = sup.observe_controller(make_status(CS::MODE_SYSID, 1203, seq++));
    EXPECT_EQ(fx.ctc_cmd, CTC::Request::CMD_ESTOP);
    EXPECT_EQ(sup.snapshot().mode, S::MODE_ESTOP);
    EXPECT_EQ(sup.snapshot().estop_reason, S::ESTOP_CONTROLLER_FAULT);
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, "without supervisor authorization"));
  }
  {
    SCOPED_TRACE("Recovery: mismatched modes while clearing and while settling");
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1204, seq));
    sup.observe_controller(make_estop_status(CS::ESTOP_EXTERNAL, 1204, seq++));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    ASSERT_TRUE(sup.command(make_request(SC::Request::CMD_BEGIN_RECOVERY)).accepted);
    ASSERT_EQ(sup.snapshot().recovery_phase, S::RECOVERY_WAIT_NORMAL_MODE);
    sup.observe_controller(make_status(CS::MODE_TEACH, 1204, seq++));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    expect_watchdog_estop(sup, "CTC mode mismatch while clearing ESTOP");

    Supervisor settling;
    uint64_t seq2 = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(settling, 1205, seq2));
    settling.observe_controller(make_estop_status(CS::ESTOP_EXTERNAL, 1205, seq2++));
    settling.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    ASSERT_TRUE(settling.command(make_request(SC::Request::CMD_BEGIN_RECOVERY)).accepted);
    settle_until(settling, CS::MODE_ESTOP, 1205, seq2,
      [](const Supervisor::State &, const Supervisor::Effects & fx) {
        return fx.ctc_cmd == CTC::Request::CMD_CLEAR_ESTOP;
      }, CS::ESTOP_EXTERNAL);
    settling.observe_controller(make_status(CS::MODE_NORMAL, 1205, seq2++));
    ASSERT_EQ(settling.snapshot().recovery_phase, S::RECOVERY_SETTLING);
    settling.observe_controller(make_estop_status(CS::ESTOP_EXTERNAL, 1205, seq2++));
    settling.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    expect_watchdog_estop(settling, "CTC mode mismatch during recovery settling");
  }
  {
    SCOPED_TRACE("Supervisor E-STOP while the controller still reports NORMAL");
    Supervisor sup;
    uint64_t seq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1206, seq));
    auto estop = make_request(SC::Request::CMD_ESTOP);
    estop.reason = "unit test";
    const auto reply = sup.command(estop);
    ASSERT_TRUE(reply.accepted);
    EXPECT_EQ(reply.effects.ctc_cmd, CTC::Request::CMD_ESTOP);
    EXPECT_EQ(sup.snapshot().estop_reason, S::ESTOP_SUPERVISOR);
    sup.observe_controller(make_status(CS::MODE_NORMAL, 1206, seq++));
    const auto relatch = sup.watchdog();
    EXPECT_EQ(relatch.ctc_cmd, CTC::Request::CMD_ESTOP);
    EXPECT_EQ(relatch.expected_controller_epoch, 0ULL);
    EXPECT_TRUE(HasFragment(relatch.cmd_reason, "Re-latching controller E-STOP"));
    // Once the controller confirms, the watchdog stops re-latching.
    sup.observe_controller(make_estop_status(CS::ESTOP_EXTERNAL, 1206, seq++));
    EXPECT_EQ(sup.watchdog().ctc_cmd, CTC::Request::CMD_NONE);
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, "ESTOP: unit test"))
      << "The initiating fault must stay visible while the controller acknowledges";

    // Lost controller heartbeat: the reactivation hint is appended exactly once and removed
    // again as soon as the controller reports.
    std::this_thread::sleep_for(std::chrono::milliseconds(280));
    EXPECT_EQ(sup.watchdog().ctc_cmd, CTC::Request::CMD_NONE);
    (void)sup.watchdog();
    EXPECT_EQ(count_fragment(sup.snapshot().detail, "Reactivate it with"), 1u);
    sup.observe_controller(make_estop_status(CS::ESTOP_EXTERNAL, 1206, seq++));
    EXPECT_EQ(count_fragment(sup.snapshot().detail, "Reactivate it with"), 0u);
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, "ESTOP: unit test"));
  }
}

// ---------------------------------------------------------------------------
// 8. Controller Command Acknowledgements: Payload/Compliance Outcomes, Telemetry
//    Reconciliation by Command Sequence, and Rejected Recovery/SysID Transitions
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, ControllerAckOutcomesAndPayloadTelemetryReconciliation)
{
  Supervisor sup;
  uint64_t seq = 1;
  ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1300, seq));
  const uint8_t mode_before = sup.snapshot().mode;

  sup.on_controller_command_ack(CTC::Request::CMD_SET_PAYLOAD, true, CTC::Response::ACK_APPLIED,
    CS::MODE_NORMAL, "ok");
  EXPECT_TRUE(HasFragment(sup.snapshot().detail, "Payload configuration accepted by CTC"));
  sup.on_controller_command_ack(CTC::Request::CMD_SET_PAYLOAD, false,
    CTC::Response::ACK_REJECTED_LIMIT, CS::MODE_NORMAL, "mass out of range");
  EXPECT_TRUE(HasFragment(sup.snapshot().detail, "Payload update rejected by CTC (4): mass out of range"));

  // Unknown outcome correlated by command sequence: older telemetry does not resolve it.
  sup.on_controller_command_ack(CTC::Request::CMD_SET_PAYLOAD, false,
    CTC::Response::ACK_OUTCOME_UNKNOWN, CS::MODE_NORMAL, "timeout", true, 50);
  EXPECT_TRUE(HasFragment(sup.snapshot().detail, "outcome unknown; reconciling"));
  {
    CS older = make_status(CS::MODE_NORMAL, 1300, seq++);
    older.last_cmd_seq = 49;
    older.last_cmd_code = CTC::Request::CMD_SET_PAYLOAD;
    older.last_cmd_result = CS::ACK_APPLIED;
    sup.observe_controller(older);
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, "outcome unknown; reconciling"));
    CS matching = older;
    matching.status_seq = seq++;
    matching.last_cmd_seq = 50;
    matching.last_cmd_result = CS::ACK_REJECTED_LIMIT;
    sup.observe_controller(matching);
    EXPECT_TRUE(HasFragment(sup.snapshot().detail,
      "Payload update rejected by CTC (reconciled via ControllerStatus, ack=4)"));
  }
  // Without a command sequence, any newer payload command record resolves the outcome.
  sup.on_controller_command_ack(CTC::Request::CMD_SET_PAYLOAD, false,
    CTC::Response::ACK_OUTCOME_UNKNOWN, CS::MODE_NORMAL, "timeout", true, 0);
  {
    CS newer = make_status(CS::MODE_NORMAL, 1300, seq++);
    newer.last_cmd_seq = 51;
    newer.last_cmd_code = CTC::Request::CMD_SET_PAYLOAD;
    newer.last_cmd_result = CS::ACK_APPLIED;
    newer.payload_mass = 0.25;
    sup.observe_controller(newer);
    EXPECT_TRUE(HasFragment(sup.snapshot().detail, "confirmed via ControllerStatus telemetry"));
    EXPECT_DOUBLE_EQ(sup.snapshot().payload_mass, 0.25);
  }

  sup.on_controller_command_ack(CTC::Request::CMD_UPDATE_COMPLIANCE_SETTINGS, true,
    CTC::Response::ACK_APPLIED, CS::MODE_NORMAL, "ok");
  EXPECT_TRUE(HasFragment(sup.snapshot().detail, "Live compliance settings updated"));
  sup.on_controller_command_ack(CTC::Request::CMD_UPDATE_COMPLIANCE_SETTINGS, false,
    CTC::Response::ACK_OUTCOME_UNKNOWN, CS::MODE_NORMAL, "timeout", true);
  EXPECT_TRUE(HasFragment(sup.snapshot().detail, "Live compliance update outcome unknown"));
  sup.on_controller_command_ack(CTC::Request::CMD_UPDATE_COMPLIANCE_SETTINGS, false,
    CTC::Response::ACK_REJECTED_STATE, CS::MODE_NORMAL, "busy");
  EXPECT_TRUE(HasFragment(sup.snapshot().detail, "Compliance update rejected by CTC (2): busy"));
  // Acknowledgements report outcomes; they never change the supervisor mode by themselves.
  EXPECT_EQ(sup.snapshot().mode, mode_before);

  // A definitive CMD_CLEAR_ESTOP rejection (other than speed) aborts recovery into E-STOP.
  {
    Supervisor rec;
    uint64_t rseq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(rec, 1301, rseq));
    rec.observe_controller(make_estop_status(CS::ESTOP_EXTERNAL, 1301, rseq++));
    rec.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
    ASSERT_TRUE(rec.command(make_request(SC::Request::CMD_BEGIN_RECOVERY)).accepted);
    settle_until(rec, CS::MODE_ESTOP, 1301, rseq,
      [](const Supervisor::State &, const Supervisor::Effects & fx) {
        return fx.ctc_cmd == CTC::Request::CMD_CLEAR_ESTOP;
      }, CS::ESTOP_EXTERNAL);
    // An unknown outcome is never treated as a rejection.
    rec.on_controller_command_ack(CTC::Request::CMD_CLEAR_ESTOP, false,
      CTC::Response::ACK_OUTCOME_UNKNOWN, CS::MODE_ESTOP, "timeout", true);
    EXPECT_EQ(rec.snapshot().mode, S::MODE_RECOVERING);
    rec.on_controller_command_ack(CTC::Request::CMD_CLEAR_ESTOP, false,
      CTC::Response::ACK_REJECTED_STATE, CS::MODE_ESTOP, "not latched");
    EXPECT_EQ(rec.snapshot().mode, S::MODE_ESTOP);
    EXPECT_EQ(rec.snapshot().estop_reason, S::ESTOP_CONTROLLER_FAULT);
    EXPECT_TRUE(HasFragment(rec.snapshot().detail, "CTC rejected CMD_CLEAR_ESTOP: not latched"));
  }

  // SysID controller-mode transitions: a speed rejection re-settles, any other rejection latches.
  {
    Supervisor sys;
    uint64_t sseq = 1;
    ASSERT_NO_FATAL_FAILURE(boot_normal(sys, 1302, sseq));
    const auto begin = sys.command(make_request(SC::Request::CMD_BEGIN_SYSID));
    ASSERT_TRUE(begin.accepted);
    const uint64_t sid = begin.session_id;
    settle_until(sys, CS::MODE_NORMAL, 1302, sseq,
      [](const Supervisor::State & st, const Supervisor::Effects &) {return !st.waiting_for_settle;});
    std::string why;
    ASSERT_TRUE(sys.reserve_motion("pre", 1, sid, why)) << why;
    EXPECT_TRUE(sys.permitted("pre"));
    sys.finish_motion("pre", true, 1, "aligned");
    ASSERT_EQ(sys.snapshot().sysid_phase, S::SYSID_WAIT_CONTROLLER_MODE);
    settle_until(sys, CS::MODE_NORMAL, 1302, sseq,
      [](const Supervisor::State &, const Supervisor::Effects & fx) {
        return fx.ctc_cmd == CTC::Request::CMD_ENTER_SYSID;
      });
    sys.on_controller_command_ack(CTC::Request::CMD_ENTER_SYSID, false,
      CTC::Response::ACK_REJECTED_SPEED, CS::MODE_NORMAL, "moving");
    EXPECT_EQ(sys.snapshot().mode, S::MODE_SYSID);
    EXPECT_TRUE(sys.snapshot().waiting_for_settle);
    EXPECT_TRUE(HasFragment(sys.snapshot().detail, "Waiting for joint speed to settle"));
    settle_until(sys, CS::MODE_NORMAL, 1302, sseq,
      [](const Supervisor::State &, const Supervisor::Effects & fx) {
        return fx.ctc_cmd == CTC::Request::CMD_ENTER_SYSID;
      });
    sys.on_controller_command_ack(CTC::Request::CMD_ENTER_SYSID, false,
      CTC::Response::ACK_REJECTED_BUSY, CS::MODE_NORMAL, "busy");
    EXPECT_EQ(sys.snapshot().mode, S::MODE_ESTOP);
    EXPECT_EQ(sys.snapshot().estop_reason, S::ESTOP_CONTROLLER_FAULT);
    EXPECT_TRUE(HasFragment(sys.snapshot().detail, "CTC rejected friction identification transition"));
  }
}

// ---------------------------------------------------------------------------
// 9. Motion Slot API: Exclusive Reservation, permitted(), Phase Order, Stale Results,
//    Cancellation and Freshness Projection in Snapshots
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, MotionSlotPermissionCancellationAndFreshnessQueries)
{
  Supervisor sup;
  uint64_t seq = 1;
  ASSERT_NO_FATAL_FAILURE(boot_normal(sup, 1400, seq));
  EXPECT_TRUE(sup.controller_fresh());
  EXPECT_EQ(sup.active_motion_key(), "");

  std::string why;
  EXPECT_FALSE(sup.reserve_motion("ctx", 7, 0, why));
  EXPECT_EQ(why, "Unknown motion context");
  EXPECT_FALSE(sup.reserve_motion("sess", 0, 9, why));
  EXPECT_EQ(why, "Normal motion requires NORMAL mode and zero session");

  ASSERT_TRUE(sup.reserve_motion("k1", 0, 0, why)) << why;
  EXPECT_EQ(sup.active_motion_key(), "k1");
  EXPECT_EQ(sup.snapshot().motion_phase, S::MOTION_PLANNING);
  EXPECT_FALSE(sup.snapshot().motion_allowed);
  EXPECT_TRUE(sup.permitted("k1"));
  EXPECT_FALSE(sup.permitted("k2"));
  EXPECT_FALSE(sup.reserve_motion("k2", 0, 0, why));
  EXPECT_EQ(why, "Motion slot busy");

  // Phases only advance PLANNING -> WAITING_CTC -> EXECUTING; repeats are idempotent.
  EXPECT_FALSE(sup.change_motion_phase("k1", S::MOTION_EXECUTING));
  EXPECT_FALSE(sup.change_motion_phase("k2", S::MOTION_WAITING_CTC));
  EXPECT_TRUE(sup.change_motion_phase("k1", S::MOTION_WAITING_CTC));
  EXPECT_TRUE(sup.change_motion_phase("k1", S::MOTION_WAITING_CTC));
  EXPECT_FALSE(sup.change_motion_phase("k1", S::MOTION_PLANNING));

  // Stale or foreign results are ignored; cancellation revokes permission.
  EXPECT_FALSE(sup.request_cancel(""));
  EXPECT_FALSE(sup.request_cancel("k2"));
  const auto stale = sup.finish_motion("k2", true, 1, "foreign");
  EXPECT_FALSE(stale.terminal_success);
  EXPECT_EQ(sup.active_motion_key(), "k1");
  ASSERT_TRUE(sup.request_cancel("k1"));
  EXPECT_FALSE(sup.permitted("k1"));
  EXPECT_FALSE(sup.change_motion_phase("k1", S::MOTION_EXECUTING));
  // A "successful" result after cancellation is not an authorized success.
  const auto cancelled = sup.finish_motion("k1", true, 1, "late success");
  EXPECT_FALSE(cancelled.terminal_success);
  EXPECT_EQ(sup.snapshot().mode, S::MODE_NORMAL);
  EXPECT_EQ(sup.active_motion_key(), "");
  EXPECT_TRUE(sup.snapshot().motion_allowed);

  // A goal-level cancel code (-8) without an explicit request also stays NORMAL.
  ASSERT_TRUE(sup.reserve_motion("k3", 0, 0, why)) << why;
  sup.finish_motion("k3", false, -8, "goal canceled");
  EXPECT_EQ(sup.snapshot().mode, S::MODE_NORMAL);
  EXPECT_TRUE(HasFragment(sup.snapshot().detail, "Normal motion cancelled"));

  // Stale controller telemetry: permission and motion admission are withdrawn, and the
  // snapshot projects the unknown controller mode instead of the last observation.
  ASSERT_TRUE(sup.reserve_motion("k4", 0, 0, why)) << why;
  for (int k = 0; k < 10; ++k) {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    sup.observe_joint_state(0.0, lite6_interfaces::shm::steady_now_ns());
  }
  EXPECT_FALSE(sup.controller_fresh());
  EXPECT_FALSE(sup.permitted("k4"));
  const auto stale_snap = sup.snapshot();
  EXPECT_FALSE(stale_snap.controller_fresh);
  EXPECT_TRUE(stale_snap.joint_states_fresh);
  EXPECT_EQ(stale_snap.controller_mode, CS::MODE_UNKNOWN);
  EXPECT_FALSE(stale_snap.motion_allowed);
  sup.observe_controller(make_status(CS::MODE_NORMAL, 1400, seq++));
  EXPECT_TRUE(sup.permitted("k4"));
  EXPECT_TRUE(sup.finish_motion("k4", true, 1, "done").terminal_success);
}

// ---------------------------------------------------------------------------
// 10. Phase Deadlines (8 s): An Unacknowledged Compliance Switch and a Settling Wait
//     That Never Settles Both Escalate to E-STOP, Neither One Prematurely
// ---------------------------------------------------------------------------
TEST(DebuggingSupervisorTest, PhaseDeadlinesEscalateToEstopOnTime)
{
  constexpr auto kModeTimeout = std::chrono::seconds(8);
  Supervisor switching;
  Supervisor settling;
  uint64_t seq_a = 1;
  uint64_t seq_b = 1;
  ASSERT_NO_FATAL_FAILURE(boot_normal(switching, 1500, seq_a));
  pump_stationary_ms(switching, CS::MODE_NORMAL, 1500, seq_a, 340);
  ASSERT_NO_FATAL_FAILURE(boot_normal(settling, 1501, seq_b));
  // Start the clocks before the commands that arm the deadlines, so elapsed >= timeout holds.
  const auto switch_start = std::chrono::steady_clock::now();
  ASSERT_TRUE(switching.command(make_request(SC::Request::CMD_CARTESIAN_IMPEDANCE)).accepted);
  ASSERT_EQ(switching.snapshot().mode, S::MODE_COMPLIANCE_SWITCHING);
  const auto settle_start = std::chrono::steady_clock::now();
  ASSERT_TRUE(settling.command(make_request(SC::Request::CMD_BEGIN_SYSID)).accepted);
  ASSERT_TRUE(settling.snapshot().waiting_for_settle);

  std::chrono::steady_clock::duration switch_elapsed{}, settle_elapsed{};
  Supervisor::Effects switch_fx, settle_fx;
  const auto deadline = std::chrono::steady_clock::now() + kModeTimeout + std::chrono::seconds(3);
  while (std::chrono::steady_clock::now() < deadline &&
    (switch_elapsed == std::chrono::steady_clock::duration{} ||
    settle_elapsed == std::chrono::steady_clock::duration{}))
  {
    // Healthy, fresh telemetry: the controller never acknowledges the switch, and the arm
    // keeps moving faster than the settle threshold during the identification pre-alignment.
    const int64_t now_ns = lite6_interfaces::shm::steady_now_ns();
    switching.observe_controller(make_status(CS::MODE_NORMAL, 1500, seq_a++));
    switching.observe_joint_state(0.0, now_ns);
    settling.observe_controller(make_status(CS::MODE_NORMAL, 1501, seq_b++));
    settling.observe_joint_state(0.1, now_ns);
    if (switch_elapsed == std::chrono::steady_clock::duration{}) {
      const auto fx = switching.watchdog();
      if (switching.snapshot().mode == S::MODE_ESTOP) {
        switch_elapsed = std::chrono::steady_clock::now() - switch_start;
        switch_fx = fx;
      }
    }
    if (settle_elapsed == std::chrono::steady_clock::duration{}) {
      const auto fx = settling.watchdog();
      if (settling.snapshot().mode == S::MODE_ESTOP) {
        settle_elapsed = std::chrono::steady_clock::now() - settle_start;
        settle_fx = fx;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_NE(switch_elapsed, std::chrono::steady_clock::duration{}) << "Switch never timed out";
  ASSERT_NE(settle_elapsed, std::chrono::steady_clock::duration{}) << "Settling never timed out";
  EXPECT_GE(switch_elapsed, kModeTimeout);
  EXPECT_GE(settle_elapsed, kModeTimeout);
  EXPECT_LT(switch_elapsed, kModeTimeout + std::chrono::seconds(1));
  EXPECT_LT(settle_elapsed, kModeTimeout + std::chrono::seconds(1));
  EXPECT_EQ(switch_fx.ctc_cmd, CTC::Request::CMD_ESTOP);
  EXPECT_EQ(settle_fx.ctc_cmd, CTC::Request::CMD_ESTOP);
  EXPECT_TRUE(HasFragment(switching.snapshot().detail,
    "Sequence phase timed out (mode acknowledgement / client response)"));
  EXPECT_TRUE(HasFragment(settling.snapshot().detail, "Physical settling timed out"));
  EXPECT_EQ(settling.snapshot().sysid_phase, S::SYSID_NONE);
  EXPECT_EQ(settling.snapshot().session_id, 0ULL);
}

}  // namespace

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
#include <string>
#include <thread>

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

}  // namespace

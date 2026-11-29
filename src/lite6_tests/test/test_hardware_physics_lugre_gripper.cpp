#include <gtest/gtest.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lite6_hardware/gripper_control.hpp"
#include "lite6_hardware/lite6_mujoco_system.hpp"
#include "lite6_hardware/lugre_friction.hpp"
#include "lite6_interfaces/msg/gripper_state.hpp"
#include "lite6_interfaces/shm_registers.hpp"
#include "lite6_interfaces/srv/gripper_command.hpp"
#include "lite6_kinematics/kinematics_engine.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include <Eigen/Geometry>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <sched.h>
#include <sys/types.h>
#include <thread>
#include <unistd.h>
#include <vector>

extern "C" {
int lite6_shm_unlink_region(const char * suffix);
}

namespace
{

using lite6_hardware::GripperControl;
using lite6_hardware::kLite6LuGreParameters;
using lite6_hardware::Lite6MujocoSystem;
using lite6_hardware::LuGreFriction;
using lite6_hardware::LuGreParameters;
using GripperCmd = lite6_interfaces::srv::GripperCommand;
using GripperState = lite6_interfaces::msg::GripperState;
using DiagArray = diagnostic_msgs::msg::DiagnosticArray;
using DiagStatus = diagnostic_msgs::msg::DiagnosticStatus;

int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void unlink_all_shm()
{
  lite6_shm_unlink_region("state");
  lite6_shm_unlink_region("perturb");
  lite6_shm_unlink_region("sysid");
}

struct MjModelDeleter
{
  void operator()(mjModel * m) const
  {
    if (m) {
      mj_deleteModel(m);
    }
  }
};

struct MjDataDeleter
{
  void operator()(mjData * d) const
  {
    if (d) {
      mj_deleteData(d);
    }
  }
};

using MjModelPtr = std::unique_ptr<mjModel, MjModelDeleter>;
using MjDataPtr = std::unique_ptr<mjData, MjDataDeleter>;

std::string read_text_file(const std::string & path)
{
  std::ifstream ifs(path);
  std::ostringstream oss;
  oss << ifs.rdbuf();
  return oss.str();
}

// ---------------------------------------------------------------------------
// 1. LuGre Dynamic Bristle Friction: All 6 Joints, Micro-Damping, Stribeck,
//    Presliding Memory, Sub-Step Invariance & 1,000,000-Step Endurance
// ---------------------------------------------------------------------------
TEST(HardwarePhysicsTest, LuGreAllJointsMicroDampingStribeckAndOneMillionSteps)
{
  ASSERT_EQ(kLite6LuGreParameters.size(), 6u);

  for (size_t j = 0; j < kLite6LuGreParameters.size(); ++j) {
    const auto & entry = kLite6LuGreParameters[j];
    const LuGreParameters p = entry.parameters;
    SCOPED_TRACE(std::string("joint=") + entry.name);

    // Parameter positivity and Stribeck ordering invariants.
    ASSERT_GT(p.fc, 0.0);
    ASSERT_GT(p.fs, p.fc);
    ASSERT_GT(p.vs, 0.0);
    ASSERT_GT(p.sigma0, 0.0);
    ASSERT_GT(p.sigma1, 0.0);
    ASSERT_GT(p.sigma2, 0.0);

    // A) Explicit micro-damping term (sigma1 * z_dot) verification.
    // On the very first step from z = 0 with v > 0: z_dot = v, so tau == (sigma1 + sigma2) * v.
    {
      LuGreFriction damp(p);
      const double v0 = 0.25;
      const double tau0 = damp.step(v0, 0.0001);
      EXPECT_NEAR(tau0, (p.sigma1 + p.sigma2) * v0, 1e-12);
      EXPECT_GT(damp.deflection(), 0.0);

      // Converge to positive steady state, then reverse velocity sharply to exercise
      // large negative z_dot = -rate * z + v_rev.
      for (int k = 0; k < 20000; ++k) {
        (void)damp.step(v0, 0.0001);
      }
      const double z_ss = damp.deflection();
      const double v_rev = -0.30;
      const double ratio = v_rev / p.vs;
      const double g_rev = p.fc + (p.fs - p.fc) * std::exp(-ratio * ratio);
      const double rate_rev = p.sigma0 * std::abs(v_rev) / g_rev;
      const double z_dot_rev = -rate_rev * z_ss + v_rev;
      const double expected_rev_tau = p.sigma0 * z_ss + p.sigma1 * z_dot_rev + p.sigma2 * v_rev;
      const double actual_rev_tau = damp.step(v_rev, 0.0001);
      EXPECT_NEAR(actual_rev_tau, expected_rev_tau, 1e-12);
    }

    // B) Steady-state Stribeck curve across positive & negative speeds.
    for (const double v : {0.002, 0.01, 0.02, 0.05, 0.2, 1.0, 3.0, -0.01, -0.5, -2.5}) {
      LuGreFriction model(p);
      double tau = 0.0;
      for (int k = 0; k < 50000; ++k) {
        tau = model.step(v, 0.0001);
      }
      const double ratio = v / p.vs;
      const double g = p.fc + (p.fs - p.fc) * std::exp(-ratio * ratio);
      const double expected_ss = std::copysign(g, v) + p.sigma2 * v;
      EXPECT_NEAR(tau, expected_ss, 1e-4) << "v=" << v;
    }

    // C) Bristle memory retention at v == 0 (z_dot == 0 -> z preserved, static torque = sigma0 * z).
    LuGreFriction mem(p);
    for (int k = 0; k < 200; ++k) {
      (void)mem.step(0.05, 0.0001);
    }
    const double z_before_stop = mem.deflection();
    ASSERT_GT(z_before_stop, 0.0);
    const double tau_at_rest = mem.step(0.0, 0.0001);
    EXPECT_DOUBLE_EQ(mem.deflection(), z_before_stop);
    EXPECT_NEAR(tau_at_rest, p.sigma0 * z_before_stop, 1e-12);

    // D) Exact exponential sub-step invariance for constant velocity.
    LuGreFriction coarse(p), fine(p);
    (void)coarse.step(0.35, 0.001);
    for (int k = 0; k < 10; ++k) {
      (void)fine.step(0.35, 0.0001);
    }
    EXPECT_NEAR(coarse.deflection(), fine.deflection(), 1e-12);
  }

  // E) 1,000,000-step (100 s at 10 kHz) sinusoidal reversal endurance stability on joint1 & joint6.
  for (const size_t idx : {size_t{0}, size_t{5}}) {
    const LuGreParameters p = kLite6LuGreParameters[idx].parameters;
    LuGreFriction stress(p);
    for (int k = 0; k < 1000000; ++k) {
      const double t = k * 0.0001;
      const double v = 2.5 * std::sin(2.0 * M_PI * 0.7 * t);
      const double tau = stress.step(v, 0.0001);
      ASSERT_TRUE(std::isfinite(tau));
      ASSERT_TRUE(std::isfinite(stress.deflection()));
      EXPECT_LE(std::abs(stress.deflection()), p.fs / p.sigma0 + 1e-9);
    }
  }
}

// ---------------------------------------------------------------------------
// 2. Direct MuJoCo Scene + GripperControl Drive, Validation, Faults,
//    Queue Saturation, Physical Cylinder & Box Grasp, and Grasp-Loss Physics
// ---------------------------------------------------------------------------
TEST(HardwarePhysicsTest, MuJoCoGripperDriveFaultsQueueAndPhysicalGrasp)
{
  const auto desc = ament_index_cpp::get_package_share_directory("lite6_description");
  const std::string xml_path = desc + "/mujoco/scene.xml";
  char err[1024]{};
  MjModelPtr model(mj_loadXML(xml_path.c_str(), nullptr, err, sizeof(err)));
  ASSERT_NE(model, nullptr) << err;
  MjDataPtr data(mj_makeData(model.get()));
  ASSERT_NE(data, nullptr);
  EXPECT_NEAR(model->opt.timestep, 0.0001, 1e-12);

  auto node = std::make_shared<rclcpp::Node>("test_gripper_hw_node");
  auto client_node = std::make_shared<rclcpp::Node>("test_gripper_client_node");

  GripperControl gripper;
  gripper.initialize(model.get(), data.get());
  gripper.configure(node);
  gripper.activate();

  std::mutex state_mtx;
  GripperState last_state;
  uint64_t state_rx_count = 0;
  auto sub = client_node->create_subscription<GripperState>(
    "/gripper/state", rclcpp::QoS(10),
    [&](const GripperState::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(state_mtx);
      last_state = *msg;
      ++state_rx_count;
    });
  auto cli = client_node->create_client<GripperCmd>("/gripper/command");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(client_node);

  std::array<double, 6> pinned_q{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  auto pin_arm = [&]() {
    for (int j = 0; j < 6; ++j) {
      data->qpos[j] = pinned_q[static_cast<size_t>(j)];
      data->qvel[j] = 0.0;
    }
  };

  auto get_state = [&]() -> GripperState {
    std::lock_guard<std::mutex> lk(state_mtx);
    return last_state;
  };

  // Wait for publisher-subscriber discovery before testing.
  ASSERT_TRUE(cli->wait_for_service(std::chrono::seconds(2)));
  {
    const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < disc_end) {
      exec.spin_some(std::chrono::milliseconds(2));
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_GT(sub->get_publisher_count(), 0u);
  }

  // Wait for a fresh /gripper/state snapshot matching pred while stepping coupled physics
  // at a bounded rate (1 coupled step per 5 ms wall tick) so physics_stamp stays fresh
  // without spinning gripper.step() uncoupled from mj_step().
  auto wait_state = [&](
    const std::function<bool(const GripperState &)> & pred,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(1500),
    bool step_physics_while_waiting = true) -> bool
  {
    uint64_t start_rx = 0;
    {
      std::lock_guard<std::mutex> lk(state_mtx);
      start_rx = state_rx_count;
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (step_physics_while_waiting) {
        pin_arm();
        const int64_t now = steady_now_ns();
        gripper.step(now, now);
        mj_step(model.get(), data.get());
      }
      exec.spin_some(std::chrono::milliseconds(2));
      {
        std::lock_guard<std::mutex> lk(state_mtx);
        if (state_rx_count > start_rx && pred(last_state)) {
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  };

  // Advance coupled 10 kHz MuJoCo + GripperControl physics for sim_seconds, then wait for
  // a freshly published /gripper/state message.
  auto advance_sim = [&](double sim_seconds) {
    const int n_steps = static_cast<int>(std::llround(sim_seconds / model->opt.timestep));
    for (int k = 0; k < n_steps; ++k) {
      pin_arm();
      const int64_t now = steady_now_ns();
      gripper.step(now, now);
      mj_step(model.get(), data.get());
      if (k % 500 == 0) {
        exec.spin_some(std::chrono::milliseconds(0));
      }
    }
    ASSERT_TRUE(wait_state([](const GripperState &) { return true; }));
  };

  // Send /gripper/command cleanly: keep physics_stamp fresh via coupled steps at <= 200 Hz
  // (never 1 MHz uncoupled spinning!).
  auto send_cmd = [&](
    uint8_t cmd, double force_override = 0.0, bool pump_physics = true)
    -> GripperCmd::Response::SharedPtr
  {
    auto req = std::make_shared<GripperCmd::Request>();
    req->command = cmd;
    req->max_force_override = force_override;
    auto fut = cli->async_send_request(req);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      if (pump_physics) {
        pin_arm();
        const int64_t now = steady_now_ns();
        gripper.step(now, now);
        mj_step(model.get(), data.get());
      }
      exec.spin_some(std::chrono::milliseconds(2));
      if (fut.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        return fut.get();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return nullptr;
  };

  advance_sim(0.05);
  {
    const auto st = get_state();
    EXPECT_TRUE(st.ready);
    EXPECT_TRUE(st.active);
    EXPECT_EQ(st.state, GripperState::STOPPED);
    EXPECT_NEAR(st.max_force, 10.0, 1e-6);
  }

  // A) Invalid commands & out-of-bounds/non-finite force overrides must be rejected.
  {
    auto r_zero_cmd = send_cmd(0);
    ASSERT_NE(r_zero_cmd, nullptr);
    EXPECT_FALSE(r_zero_cmd->accepted);

    auto r_bad_cmd = send_cmd(99);
    ASSERT_NE(r_bad_cmd, nullptr);
    EXPECT_FALSE(r_bad_cmd->accepted);

    auto r_too_low = send_cmd(GripperCmd::Request::CLOSE, 0.05);
    ASSERT_NE(r_too_low, nullptr);
    EXPECT_FALSE(r_too_low->accepted);

    auto r_just_below_min = send_cmd(GripperCmd::Request::CLOSE, 1.19);
    ASSERT_NE(r_just_below_min, nullptr);
    EXPECT_FALSE(r_just_below_min->accepted);

    auto r_too_high = send_cmd(GripperCmd::Request::CLOSE, 10.01);
    ASSERT_NE(r_too_high, nullptr);
    EXPECT_FALSE(r_too_high->accepted);

    auto r_way_high = send_cmd(GripperCmd::Request::CLOSE, 50.0);
    ASSERT_NE(r_way_high, nullptr);
    EXPECT_FALSE(r_way_high->accepted);

    auto r_nan = send_cmd(GripperCmd::Request::CLOSE, std::numeric_limits<double>::quiet_NaN());
    ASSERT_NE(r_nan, nullptr);
    EXPECT_FALSE(r_nan->accepted);

    auto r_inf = send_cmd(GripperCmd::Request::CLOSE, std::numeric_limits<double>::infinity());
    ASSERT_NE(r_inf, nullptr);
    EXPECT_FALSE(r_inf->accepted);
  }

  // Every finite nonpositive override selects the configured default force.
  for (double value : {-1.0, -std::numeric_limits<double>::max(), 0.0}) {
    auto response = send_cmd(GripperCmd::Request::OPEN, value);
    ASSERT_TRUE(response && response->accepted);
    advance_sim(0.02);
    EXPECT_NEAR(get_state().max_force, 10.0, 1e-6);
  }

  // B) Free-air CLOSE with 8.0 N override -> settles to CLOSED with exact fields.
  {
    auto r_close = send_cmd(GripperCmd::Request::CLOSE, 8.0);
    ASSERT_TRUE(r_close && r_close->accepted);
    advance_sim(0.8);
    EXPECT_TRUE(gripper.finite());
    const auto st = get_state();
    EXPECT_EQ(st.state, GripperState::CLOSED);
    EXPECT_EQ(st.last_command, GripperCmd::Request::CLOSE);
    EXPECT_EQ(st.last_cmd_result, GripperState::CMD_RES_SUCCEEDED);
    EXPECT_EQ(st.applied_sequence, r_close->sequence);
    EXPECT_NEAR(st.max_force, 8.0, 1e-6);
    EXPECT_NEAR(st.position[0], 0.0, 0.001);
    EXPECT_NEAR(st.position[1], 0.0, 0.001);
    EXPECT_LT(std::abs(st.velocity[0]), 0.005);
    EXPECT_LT(std::abs(st.velocity[1]), 0.005);
  }

  // C) Free-air OPEN with 0.0 override -> resets max_force back to configured default (10.0 N).
  {
    auto r_open = send_cmd(GripperCmd::Request::OPEN, 0.0);
    ASSERT_TRUE(r_open && r_open->accepted);
    advance_sim(0.8);
    const auto st = get_state();
    EXPECT_EQ(st.state, GripperState::OPEN);
    EXPECT_EQ(st.last_command, GripperCmd::Request::OPEN);
    EXPECT_EQ(st.last_cmd_result, GripperState::CMD_RES_SUCCEEDED);
    EXPECT_EQ(st.applied_sequence, r_open->sequence);
    EXPECT_NEAR(st.max_force, 10.0, 1e-6);
    EXPECT_NEAR(st.position[0], -0.0081, 0.001);
    EXPECT_NEAR(st.position[1], 0.0081, 0.001);
  }

  // D) Mid-travel STOP removes motor drive immediately & reports CMD_RES_STOPPED.
  {
    auto r_close2 = send_cmd(GripperCmd::Request::CLOSE, 10.0);
    ASSERT_TRUE(r_close2 && r_close2->accepted);
    advance_sim(0.08);
    auto r_stop = send_cmd(GripperCmd::Request::STOP);
    ASSERT_TRUE(r_stop && r_stop->accepted);
    advance_sim(0.05);
    const auto st = get_state();
    EXPECT_EQ(st.state, GripperState::STOPPED);
    EXPECT_EQ(st.last_command, GripperCmd::Request::STOP);
    EXPECT_EQ(st.last_cmd_result, GripperState::CMD_RES_STOPPED);
    EXPECT_DOUBLE_EQ(st.effort, 0.0);
  }

  // E) Motion queue saturation (32 slots): 33rd motion command rejected while STOP still bypasses!
  {
    // Refresh physics_stamp once, then enqueue without stepping physics so the SPSC queue fills.
    const int64_t now0 = steady_now_ns();
    gripper.step(now0, now0);
    int accepted_count = 0;
    bool rejected_full = false;
    for (int k = 0; k < 40; ++k) {
      auto resp = send_cmd(
        (k % 2 == 0) ? GripperCmd::Request::CLOSE : GripperCmd::Request::OPEN, 0.0, false);
      ASSERT_NE(resp, nullptr);
      if (resp->accepted) {
        ++accepted_count;
      } else {
        rejected_full = (resp->detail.find("full") != std::string::npos);
        break;
      }
    }
    EXPECT_EQ(accepted_count, 32);
    EXPECT_TRUE(rejected_full);

    // STOP uses dedicated LatestSnapshot channel and must STILL be accepted when motion queue is full.
    auto r_stop = send_cmd(GripperCmd::Request::STOP, 0.0, false);
    ASSERT_NE(r_stop, nullptr);
    EXPECT_TRUE(r_stop->accepted);

    // Stepping now drains the queue and applies the latest STOP cleanly.
    advance_sim(0.05);
    EXPECT_EQ(get_state().state, GripperState::STOPPED);
    EXPECT_EQ(get_state().last_cmd_result, GripperState::CMD_RES_STOPPED);
  }

  // F) Stale boundary_ns (>= 100 ms lag) forces BLOCKED and recovers cleanly once fresh.
  {
    auto r_close = send_cmd(GripperCmd::Request::CLOSE);
    ASSERT_TRUE(r_close && r_close->accepted);
    advance_sim(0.03);  // now CLOSING / CMD_RES_IN_PROGRESS

    const int64_t now = steady_now_ns();
    gripper.step(now - 200'000'000LL, now);
    ASSERT_TRUE(wait_state(
      [](const GripperState & s) { return s.state == GripperState::BLOCKED; },
      std::chrono::milliseconds(500), false));
    const auto st_blocked = get_state();
    EXPECT_FALSE(st_blocked.ready);
    EXPECT_EQ(st_blocked.last_cmd_result, GripperState::CMD_RES_BLOCKED);

    // Fresh boundary restores STOPPED and ready == true.
    advance_sim(0.02);
    const auto st_ok = get_state();
    EXPECT_TRUE(st_ok.ready);
    EXPECT_EQ(st_ok.state, GripperState::STOPPED);
  }

  // G) Stale command age (> 250 ms between service enqueue and physics consumption) triggers FAULT
  //    and reports the expiry, not a travel timeout; the next fresh command clears the cause.
  auto is_stale_fault_detail = [](const std::string & detail) {
    return detail.find("expired") != std::string::npos &&
           detail.find("250 ms") != std::string::npos &&
           detail.find("Travel timed out") == std::string::npos;
  };
  auto queue_stale_close = [&]() {
    const int64_t now0 = steady_now_ns();
    gripper.step(now0, now0);
    auto r_stale = send_cmd(GripperCmd::Request::CLOSE, 0.0, false);
    ASSERT_TRUE(r_stale && r_stale->accepted);
    // Let the queued command age past kCommandAgeNs (250 ms) before stepping physics.
    std::this_thread::sleep_for(std::chrono::milliseconds(270));
    const int64_t now1 = steady_now_ns();
    gripper.step(now1, now1);
    ASSERT_TRUE(wait_state(
      [](const GripperState & s) { return s.state == GripperState::FAULT; },
      std::chrono::milliseconds(500), true));
    const auto st = get_state();
    EXPECT_EQ(st.applied_sequence, r_stale->sequence);
    EXPECT_EQ(st.last_cmd_result, GripperState::CMD_RES_FAULT);
    EXPECT_DOUBLE_EQ(st.effort, 0.0);
    EXPECT_TRUE(is_stale_fault_detail(st.detail)) << st.detail;
  };
  {
    queue_stale_close();
    // A fresh command recovers from the stale-command FAULT; no stale cause lingers.
    auto r_open = send_cmd(GripperCmd::Request::OPEN);
    ASSERT_TRUE(r_open && r_open->accepted);
    advance_sim(0.8);
    const auto st = get_state();
    EXPECT_EQ(st.state, GripperState::OPEN);
    EXPECT_EQ(st.applied_sequence, r_open->sequence);
    EXPECT_EQ(st.last_cmd_result, GripperState::CMD_RES_SUCCEEDED);
    EXPECT_EQ(st.detail, "Open");
  }

  // H) Obstructed travel_timeout (8.0 s sim time) triggers FAULT & shuts off motor drive.
  {
    const int left_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "gripper_left_finger");
    const int right_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "gripper_right_finger");
    ASSERT_GE(left_jnt, 0);
    ASSERT_GE(right_jnt, 0);
    const int l_qpos = model->jnt_qposadr[left_jnt];
    const int r_qpos = model->jnt_qposadr[right_jnt];
    const int l_dof = model->jnt_dofadr[left_jnt];
    const int r_dof = model->jnt_dofadr[right_jnt];

    auto r_obstruct = send_cmd(GripperCmd::Request::CLOSE);
    ASSERT_TRUE(r_obstruct && r_obstruct->accepted);

    // Artificially hold jaws stationary halfway open (obstructed in free air with no movable body)
    // until travel_timeout (8.0 s) expires.
    const int timeout_steps = 81000;  // 8.1 s sim time (~50 ms wall time)
    for (int k = 0; k < timeout_steps; ++k) {
      pin_arm();
      data->qpos[l_qpos] = -0.004;
      data->qpos[r_qpos] = 0.004;
      data->qvel[l_dof] = 0.0;
      data->qvel[r_dof] = 0.0;
      const int64_t now = steady_now_ns();
      gripper.step(now, now);
      mj_step(model.get(), data.get());
      if (k % 2000 == 0) {
        exec.spin_some(std::chrono::milliseconds(0));
      }
    }
    ASSERT_TRUE(wait_state(
      [](const GripperState & s) { return s.state == GripperState::FAULT; },
      std::chrono::milliseconds(500), true));
    EXPECT_EQ(get_state().last_cmd_result, GripperState::CMD_RES_FAULT);
    EXPECT_DOUBLE_EQ(get_state().effort, 0.0);
    EXPECT_EQ(get_state().applied_sequence, r_obstruct->sequence);
    EXPECT_EQ(
      get_state().detail, "Travel timed out; motor drive off. Check obstruction, then retry");

    // STOP leaves FAULT and clears the travel-timeout cause.
    auto r_stop = send_cmd(GripperCmd::Request::STOP);
    ASSERT_TRUE(r_stop && r_stop->accepted);
    advance_sim(0.05);
    EXPECT_EQ(get_state().state, GripperState::STOPPED);
    EXPECT_EQ(get_state().last_cmd_result, GripperState::CMD_RES_STOPPED);
    EXPECT_EQ(get_state().detail, "Stopped; motor drive off");

    // A later stale command reports its own cause rather than the earlier travel timeout.
    queue_stale_close();
  }

  // I) Physical cylinder grasp, grasp-loss recovery (GRASPED -> CLOSING -> CLOSED),
  //    and physical box grasp.
  auto r_open2 = send_cmd(GripperCmd::Request::OPEN);
  ASSERT_TRUE(r_open2 && r_open2->accepted);
  advance_sim(0.8);
  ASSERT_EQ(get_state().state, GripperState::OPEN);

  const auto kin_pkg = ament_index_cpp::get_package_share_directory("lite6_kinematics");
  lite6_kinematics::KinematicsEngine kin;
  ASSERT_TRUE(kin.load_ik_config(kin_pkg + "/config/ik_config.yaml"));
  ASSERT_TRUE(kin.init_robot_model(desc + "/urdf/lite6_arm.urdf", kin_pkg + "/config/lite6.srdf"));
  ASSERT_TRUE(kin.load_limits(kin_pkg + "/config/kinematic_limits.yaml"));
  const Eigen::Matrix3d R_down = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Isometry3d T_grasp =
    Eigen::Translation3d(0.240, -0.150, 0.085) * Eigen::Isometry3d(R_down);
  const std::array<double, 6> q_seed{0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
  std::vector<std::array<double, 6>> sols;
  ASSERT_EQ(
    kin.solve_optimal_ik(T_grasp.matrix(), q_seed, sols, false),
    lite6_kinematics::IKResult::SUCCESS);
  ASSERT_FALSE(sols.empty());
  pinned_q = sols.front();

  const int cyl_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "grasp_cylinder_free");
  const int box_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "grasp_box_free");
  ASSERT_GE(cyl_jnt, 0);
  ASSERT_GE(box_jnt, 0);
  const int cyl_adr = model->jnt_qposadr[cyl_jnt];
  const int cyl_vadr = model->jnt_dofadr[cyl_jnt];
  const int box_adr = model->jnt_qposadr[box_jnt];
  const int box_vadr = model->jnt_dofadr[box_jnt];

  auto place_free_body = [&](int qadr, int vadr, double x, double y, double z) {
    data->qpos[qadr + 0] = x;
    data->qpos[qadr + 1] = y;
    data->qpos[qadr + 2] = z;
    data->qpos[qadr + 3] = 1.0;
    data->qpos[qadr + 4] = 0.0;
    data->qpos[qadr + 5] = 0.0;
    data->qpos[qadr + 6] = 0.0;
    for (int k = 0; k < 6; ++k) {
      data->qvel[vadr + k] = 0.0;
    }
  };

  pin_arm();
  place_free_body(cyl_adr, cyl_vadr, 0.240, -0.150, 0.050);
  place_free_body(box_adr, box_vadr, 0.240, 0.150, 0.025);
  mj_forward(model.get(), data.get());

  auto r_grasp = send_cmd(GripperCmd::Request::CLOSE);
  ASSERT_TRUE(r_grasp && r_grasp->accepted);
  advance_sim(1.2);
  {
    const auto st = get_state();
    EXPECT_EQ(st.state, GripperState::GRASPED);
    EXPECT_EQ(st.last_cmd_result, GripperState::CMD_RES_SUCCEEDED);
    // Jaws must stop on the cylinder walls, well before closing to 0.
    EXPECT_LT(st.position[0], -0.002);
    EXPECT_GT(st.position[1], 0.002);
  }

  // Simulate sudden grasp slip/loss by pulling the cylinder away -> after grasp_loss_time (0.10 s)
  // gripper transitions GRASPED -> CLOSING and then settles to CLOSED.
  place_free_body(cyl_adr, cyl_vadr, 0.550, -0.150, 0.050);
  mj_forward(model.get(), data.get());
  advance_sim(0.15);
  {
    const auto st = get_state();
    EXPECT_TRUE(st.state == GripperState::CLOSING || st.state == GripperState::CLOSED)
      << "Unexpected state after object removed: " << static_cast<int>(st.state);
  }
  advance_sim(0.8);
  EXPECT_EQ(get_state().state, GripperState::CLOSED);

  // Grasp the movable box as well.
  auto r_open3 = send_cmd(GripperCmd::Request::OPEN);
  ASSERT_TRUE(r_open3 && r_open3->accepted);
  advance_sim(0.8);
  ASSERT_EQ(get_state().state, GripperState::OPEN);

  const Eigen::Isometry3d T_box =
    Eigen::Translation3d(0.240, -0.150, 0.070) * Eigen::Isometry3d(R_down);
  sols.clear();
  ASSERT_EQ(
    kin.solve_optimal_ik(T_box.matrix(), q_seed, sols, false),
    lite6_kinematics::IKResult::SUCCESS);
  ASSERT_FALSE(sols.empty());
  pinned_q = sols.front();
  pin_arm();
  place_free_body(box_adr, box_vadr, 0.240, -0.150, 0.025);
  mj_forward(model.get(), data.get());

  auto r_grasp_box = send_cmd(GripperCmd::Request::CLOSE);
  ASSERT_TRUE(r_grasp_box && r_grasp_box->accepted);
  advance_sim(1.2);
  EXPECT_EQ(get_state().state, GripperState::GRASPED);

  // J) Deactivation forces BLOCKED and rejects service commands; reactivation resets state cleanly.
  gripper.deactivate();
  ASSERT_TRUE(wait_state(
    [](const GripperState & s) { return s.state == GripperState::BLOCKED && !s.active; },
    std::chrono::milliseconds(500), false));
  auto r_inactive = send_cmd(GripperCmd::Request::OPEN, 0.0, false);
  ASSERT_NE(r_inactive, nullptr);
  EXPECT_FALSE(r_inactive->accepted);

  gripper.activate();
  advance_sim(0.05);
  {
    const auto st = get_state();
    EXPECT_TRUE(st.ready);
    EXPECT_EQ(st.state, GripperState::STOPPED);
    EXPECT_EQ(st.last_cmd_result, GripperState::CMD_RES_NONE);
    EXPECT_NEAR(st.max_force, 10.0, 1e-6);
  }
  gripper.deactivate();
}

// ---------------------------------------------------------------------------
// 3. Lite6MujocoSystem Lifecycle, Interface Exports, Live SHM Telemetry,
//    SysID Ring Stream, Mouse Perturbation Validation & Fault Latches
// ---------------------------------------------------------------------------

// Returns the kernel thread ids of live (not zombie/dead) threads of this process whose comm
// name equals `name`.
std::vector<pid_t> threads_named(const std::string & name)
{
  std::vector<pid_t> tids;
  DIR * dir = ::opendir("/proc/self/task");
  if (dir == nullptr) {
    return tids;
  }
  while (const dirent * entry = ::readdir(dir)) {
    if (entry->d_name[0] == '.') {
      continue;
    }
    const std::string task = std::string("/proc/self/task/") + entry->d_name;
    std::ifstream comm(task + "/comm");
    std::string value;
    if (!std::getline(comm, value) || value != name) {
      continue;
    }
    // /proc/<tid>/stat: "tid (comm) state ..."; the comm may contain spaces or parentheses.
    std::ifstream stat_file(task + "/stat");
    std::string stat;
    std::getline(stat_file, stat);
    const auto close = stat.rfind(')');
    const char state = (close != std::string::npos && close + 2 < stat.size()) ? stat[close + 2] : '?';
    if (state != 'Z' && state != 'X') {
      tids.push_back(static_cast<pid_t>(std::strtol(entry->d_name, nullptr, 10)));
    }
  }
  ::closedir(dir);
  return tids;
}

// pthread_join() returns once the thread has released its stack, which can be shortly before
// the kernel stops listing the exiting task; poll briefly instead of sampling once.
bool wait_until_no_thread_named(
  const std::string & name, std::chrono::milliseconds timeout = std::chrono::milliseconds(3000))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!threads_named(name).empty()) {
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return true;
}

// Deterministic fault injection for the physics thread without touching production code.
//
// The calling thread and the named worker are pinned onto one CPU and the worker is moved to
// SCHED_IDLE. A SCHED_IDLE task never preempts a runnable SCHED_OTHER task on wakeup and gets a
// share of about 0.3 % while the caller stays runnable, so the worker makes no meaningful
// progress until the caller blocks. Lowering a thread of one's own process to SCHED_IDLE needs no
// privilege; raising it back would, so the worker keeps SCHED_IDLE until the next lifecycle
// transition joins it. On destruction both threads get their original CPU affinity back, which
// lets the idle-class worker run on any idle CPU again.
class ScopedThreadStarvation
{
public:
  explicit ScopedThreadStarvation(
    const std::string & thread_name,
    std::chrono::milliseconds find_timeout = std::chrono::milliseconds(2000))
  {
    if (::sched_getaffinity(0, sizeof(saved_), &saved_) != 0) {
      reason_ = std::string("sched_getaffinity: ") + std::strerror(errno);
      return;
    }
    have_saved_ = true;
    int cpu = -1;
    for (int c = 0; c < CPU_SETSIZE && cpu < 0; ++c) {
      if (CPU_ISSET(c, &saved_)) {
        cpu = c;
      }
    }
    if (cpu < 0) {
      reason_ = "calling thread has an empty CPU affinity mask";
      return;
    }
    std::vector<pid_t> tids;
    const auto deadline = std::chrono::steady_clock::now() + find_timeout;
    while ((tids = threads_named(thread_name)).size() != 1 &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (tids.size() != 1) {
      reason_ = "expected exactly one thread named '" + thread_name + "', found " +
        std::to_string(tids.size());
      return;
    }
    worker_ = tids.front();
    cpu_set_t one;
    CPU_ZERO(&one);
    CPU_SET(cpu, &one);
    if (::sched_setaffinity(0, sizeof(one), &one) != 0) {
      reason_ = std::string("pin caller: ") + std::strerror(errno);
      return;
    }
    if (::sched_setaffinity(worker_, sizeof(one), &one) != 0) {
      reason_ = std::string("pin worker: ") + std::strerror(errno);
      return;
    }
    sched_param param{};
    param.sched_priority = 0;
    if (::sched_setscheduler(worker_, SCHED_IDLE, &param) != 0) {
      reason_ = std::string("SCHED_IDLE worker: ") + std::strerror(errno);
      return;
    }
    engaged_ = true;
  }

  ~ScopedThreadStarvation()
  {
    if (have_saved_) {
      (void)::sched_setaffinity(0, sizeof(saved_), &saved_);
      if (worker_ != 0) {
        (void)::sched_setaffinity(worker_, sizeof(saved_), &saved_);
      }
    }
  }

  ScopedThreadStarvation(const ScopedThreadStarvation &) = delete;
  ScopedThreadStarvation & operator=(const ScopedThreadStarvation &) = delete;

  bool engaged() const {return engaged_;}
  const std::string & reason() const {return reason_;}

private:
  cpu_set_t saved_{};
  bool have_saved_ = false;
  bool engaged_ = false;
  pid_t worker_ = 0;
  std::string reason_;
};

// Keeps the calling thread runnable (never blocking) for `duration`.
void busy_wait(std::chrono::nanoseconds duration)
{
  const auto until = std::chrono::steady_clock::now() + duration;
  while (std::chrono::steady_clock::now() < until) {
  }
}

std::string diag_value(const DiagStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return {};
}

class MujocoSystemFixture : public ::testing::Test
{
protected:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using ReturnType = hardware_interface::return_type;

  void SetUp() override
  {
    unlink_all_shm();
    const auto desc = ament_index_cpp::get_package_share_directory("lite6_description");
    const std::string urdf_xml = read_text_file(desc + "/urdf/lite6.urdf");
    ASSERT_FALSE(urdf_xml.empty());
    const auto hw_infos = hardware_interface::parse_control_resources_from_urdf(urdf_xml);
    ASSERT_EQ(hw_infos.size(), 1u);
    valid_info_ = hw_infos.front();

    exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    diag_node_ = std::make_shared<rclcpp::Node>(
      "test_mujoco_sys_diag_client_" + std::to_string(++instance_counter_));
    exec_->add_node(diag_node_);
    diag_sub_ = diag_node_->create_subscription<DiagArray>(
      "/simulation/diagnostics", rclcpp::QoS(10).best_effort(),
      [this](const DiagArray::SharedPtr msg) {
        for (const auto & st : msg->status) {
          if (st.name == "lite6_simulation/timing") {
            std::lock_guard<std::mutex> lk(diag_mtx_);
            last_diag_ = st;
            ++diag_count_;
          }
        }
      });
  }

  void TearDown() override
  {
    if (sys_) {
      // Idempotent: every transition stops and joins the physics thread.
      EXPECT_EQ(sys_->on_deactivate(active_state()), CallbackReturn::SUCCESS);
      EXPECT_EQ(sys_->on_cleanup(inactive_state()), CallbackReturn::SUCCESS);
    }
    cmd_ifaces_.clear();
    state_ifaces_.clear();
    sys_.reset();
    diag_sub_.reset();
    if (exec_ && diag_node_) {
      exec_->remove_node(diag_node_);
    }
    diag_node_.reset();
    exec_.reset();
    unlink_all_shm();
    EXPECT_TRUE(wait_until_no_thread_named("lite6_physics")) << "Physics thread outlived its system";
  }

  static rclcpp_lifecycle::State unconfigured_state()
  {
    return rclcpp_lifecycle::State(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  }
  static rclcpp_lifecycle::State inactive_state()
  {
    return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  }
  static rclcpp_lifecycle::State active_state()
  {
    return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
  }

  hardware_interface::HardwareComponentParams make_params(const std::string & priority = "0")
  {
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = valid_info_;
    params.hardware_info.hardware_parameters["physics_thread_priority"] = priority;
    params.clock = diag_node_->get_clock();
    params.logger = rclcpp::get_logger("test_lite6_mujoco_sys");
    params.executor = exec_;
    return params;
  }

  // init -> export interfaces -> configure -> activate, leaving physics in its startup hold.
  void bring_up_active()
  {
    sys_ = std::make_unique<Lite6MujocoSystem>();
    ASSERT_EQ(sys_->init(make_params("0")), CallbackReturn::SUCCESS);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    state_ifaces_ = sys_->export_state_interfaces();
    cmd_ifaces_ = sys_->export_command_interfaces();
#pragma GCC diagnostic pop
    ASSERT_EQ(cmd_ifaces_.size(), 6u);
    ASSERT_EQ(sys_->on_configure(unconfigured_state()), CallbackReturn::SUCCESS);
    ASSERT_EQ(sys_->on_activate(inactive_state()), CallbackReturn::SUCCESS);
  }

  // on_activate() zeroes the command buffer, so efforts must be set after activation.
  void set_efforts(const std::array<double, 6> & efforts)
  {
    for (size_t i = 0; i < 6; ++i) {
      ASSERT_TRUE(cmd_ifaces_[i].set_value(efforts[i]));
    }
  }

  // Submits an effective (> 0.01 Nm) effort, which releases the startup hold, and waits until
  // diagnostics confirm that physics runs independently.
  void start_physics()
  {
    ASSERT_NO_FATAL_FAILURE(set_efforts({0.5, 0.0, 0.0, 0.0, 0.0, 0.0}));
    ASSERT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::OK);
    ASSERT_TRUE(wait_diag([](const DiagStatus & st) {
      // A single write leaves diagnostics at WARN ("control write is late"), never ERROR.
      return st.level != DiagStatus::ERROR && diag_value(st, "started") == "true" &&
             diag_value(st, "physics_active") == "true";
    })) << "Physics did not leave its startup hold: " << last_diag().message;
  }

  // Waits for a diagnostics message received after the call that satisfies pred.
  bool wait_diag(
    const std::function<bool(const DiagStatus &)> & pred,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(2000))
  {
    uint64_t start_count = 0;
    {
      std::lock_guard<std::mutex> lk(diag_mtx_);
      start_count = diag_count_;
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      exec_->spin_some(std::chrono::milliseconds(2));
      {
        std::lock_guard<std::mutex> lk(diag_mtx_);
        if (diag_count_ > start_count && pred(last_diag_)) {
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }

  DiagStatus last_diag()
  {
    std::lock_guard<std::mutex> lk(diag_mtx_);
    return last_diag_;
  }

  static bool diag_error_contains(const DiagStatus & st, const std::string & text)
  {
    return st.level == DiagStatus::ERROR && st.message.find(text) != std::string::npos;
  }

  hardware_interface::HardwareInfo valid_info_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  rclcpp::Node::SharedPtr diag_node_;
  rclcpp::Subscription<DiagArray>::SharedPtr diag_sub_;
  std::mutex diag_mtx_;
  DiagStatus last_diag_;
  uint64_t diag_count_ = 0;
  std::unique_ptr<Lite6MujocoSystem> sys_;
  std::vector<hardware_interface::StateInterface> state_ifaces_;
  std::vector<hardware_interface::CommandInterface> cmd_ifaces_;
  const rclcpp::Duration period_ = rclcpp::Duration::from_seconds(0.001);
  static inline int instance_counter_ = 0;
};

// A) Negative on_init validations: joint count, unknown arm joint, scheduling priority.
TEST_F(MujocoSystemFixture, InitRejectsInvalidHardwareInfo)
{
  {
    Lite6MujocoSystem bad_sys;
    auto p = make_params("0");
    p.hardware_info.joints.pop_back();
    EXPECT_EQ(bad_sys.init(p), CallbackReturn::ERROR);
  }
  {
    // A renamed arm joint has neither LuGre parameters nor a MuJoCo joint/actuator.
    Lite6MujocoSystem bad_sys;
    auto p = make_params("0");
    p.hardware_info.joints.front().name = "joint_unknown";
    EXPECT_EQ(bad_sys.init(p), CallbackReturn::ERROR);
  }
  for (const char * bad_prio : {"-1", "100", "60abc", "not_an_int", ""}) {
    Lite6MujocoSystem bad_sys;
    EXPECT_EQ(bad_sys.init(make_params(bad_prio)), CallbackReturn::ERROR) << "prio=" << bad_prio;
  }
  // Both inclusive priority bounds are accepted (scheduling itself is requested on activation).
  for (const char * good_prio : {"0", "99"}) {
    Lite6MujocoSystem good_sys;
    EXPECT_EQ(good_sys.init(make_params(good_prio)), CallbackReturn::SUCCESS)
      << "prio=" << good_prio;
  }
  EXPECT_TRUE(threads_named("lite6_physics").empty()) << "init() must not start physics";
}

// B) Positive lifecycle with SCHED_OTHER (priority 0): exports, SHM regions, startup hold,
//    VisualStatePod/JointStatePod/SysID ring telemetry, perturbation sanitization, diagnostics.
TEST_F(MujocoSystemFixture, LifecycleExportsShmTelemetryAndHealthyDiagnostics)
{
  sys_ = std::make_unique<Lite6MujocoSystem>();
  ASSERT_EQ(sys_->init(make_params("0")), CallbackReturn::SUCCESS);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  state_ifaces_ = sys_->export_state_interfaces();
  cmd_ifaces_ = sys_->export_command_interfaces();
#pragma GCC diagnostic pop
  ASSERT_EQ(state_ifaces_.size(), 26u);  // 6*(pos,vel,eff) + 2*(pos,vel,acc,eff)
  ASSERT_EQ(cmd_ifaces_.size(), 6u);     // 6 arm effort commands
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_EQ(cmd_ifaces_[i].get_interface_name(), "effort");
    EXPECT_EQ(cmd_ifaces_[i].get_prefix_name(), "joint" + std::to_string(i + 1));
  }

  ASSERT_EQ(sys_->on_configure(unconfigured_state()), CallbackReturn::SUCCESS);

  // Verify state & sysid SHM regions were created and initialized.
  lite6_interfaces::shm::ShmHandle<lite6_interfaces::shm::StateShmSegment> state_shm;
  lite6_interfaces::shm::ShmHandle<lite6_interfaces::shm::SysIdShmSegment> sysid_shm;
  ASSERT_TRUE(state_shm.open(false));
  // SysID consumer writes consumer_active, consumer_heartbeat_ns, and ring.tail -> requires RW mapping.
  ASSERT_TRUE(sysid_shm.open(true));
  {
    lite6_interfaces::shm::JointStatePod jp{};
    uint64_t seq = 0;
    ASSERT_TRUE(state_shm->joint_state.read(jp, seq));
    EXPECT_EQ(jp.valid, 1U);
  }

  // Create PerturbShmSegment before activation to test mouse perturbation ingestion & sanitization.
  lite6_interfaces::shm::ShmHandle<lite6_interfaces::shm::PerturbShmSegment> perturb_shm;
  ASSERT_TRUE(perturb_shm.open(true));

  ASSERT_EQ(sys_->on_activate(inactive_state()), CallbackReturn::SUCCESS);

  // Until the first effective effort the pose is held and diagnostics say so.
  ASSERT_TRUE(wait_diag([](const DiagStatus & st) {
    return st.level == DiagStatus::OK && diag_value(st, "physics_active") == "true" &&
           diag_value(st, "started") == "false";
  })) << last_diag().message;
  EXPECT_NE(last_diag().message.find("Waiting for first effective effort"), std::string::npos);
  // Sub-threshold (|effort| <= 0.01 Nm) commands keep the startup hold.
  ASSERT_NO_FATAL_FAILURE(set_efforts({0.01, -0.01, 0.0, 0.0, 0.0, 0.0}));
  ASSERT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::OK);
  ASSERT_TRUE(wait_diag([](const DiagStatus & st) {return diag_value(st, "started") == "false";}));

  ASSERT_NO_FATAL_FAILURE(start_physics());

  // Pump read()/write() while physics advances and verify VisualStatePod, JointStatePod,
  // SysID ring capture, and invalid mouse perturbation resilience.
  sysid_shm->consumer_heartbeat_ns.store(steady_now_ns(), std::memory_order_release);
  sysid_shm->consumer_active.store(1U, std::memory_order_release);

  // Publish an invalid mouse perturbation (out-of-range body_id & NaN) — must be ignored safely.
  {
    lite6_interfaces::shm::MousePerturbationPod bad_pod{};
    bad_pod.issued_ns = steady_now_ns();
    bad_pod.body_id = 9999;
    bad_pod.active = mjPERT_TRANSLATE;
    bad_pod.refpos[0] = std::numeric_limits<double>::quiet_NaN();
    bad_pod.refquat[0] = 1.0;
    bad_pod.localmass = 1.0;
    perturb_shm->mouse_perturbation.write(bad_pod);
  }

  for (int k = 0; k < 40; ++k) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    ASSERT_EQ(sys_->read(diag_node_->now(), period_), ReturnType::OK);
    ASSERT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::OK);
    exec_->spin_some(std::chrono::milliseconds(0));
  }
  sysid_shm->consumer_active.store(0U, std::memory_order_release);

  // Exported state interfaces mirror the latest physics snapshot.
  for (const auto & si : state_ifaces_) {
    const auto value = si.get_optional<double>();
    ASSERT_TRUE(value.has_value()) << si.get_name();
    EXPECT_TRUE(std::isfinite(*value)) << si.get_name();
  }

  // Check VisualStatePod & JointStatePod & SysId ring contents.
  {
    lite6_interfaces::shm::VisualStatePod vp{};
    uint64_t vseq = 0;
    ASSERT_TRUE(state_shm->visual_state.read(vp, vseq));
    EXPECT_EQ(vp.valid, 1U);
    EXPECT_EQ(vp.active, 1U);
    EXPECT_GT(vp.steps, 0ULL);
    EXPECT_GT(vp.simulation_time, 0.0);
    EXPECT_NEAR(vp.simulation_time, 1e-4 * static_cast<double>(vp.steps), 1e-9);
    for (int i = 0; i < 14; ++i) {
      EXPECT_TRUE(std::isfinite(vp.object_qpos[i]));
    }

    lite6_interfaces::shm::JointStatePod jp{};
    uint64_t jseq = 0;
    ASSERT_TRUE(state_shm->joint_state.read(jp, jseq));
    EXPECT_EQ(jp.valid, 1U);
    EXPECT_GT(jp.sequence, 1ULL);
    EXPECT_TRUE(lite6_interfaces::shm::is_stamp_fresh(
      jp.steady_stamp_ns, steady_now_ns(), 500'000'000LL));

    lite6_interfaces::shm::SysIdSamplePod sample{};
    size_t popped = 0;
    uint64_t prev_step = 0;
    while (sysid_shm->ring.pop_batch(&sample, 1) == 1) {
      EXPECT_GE(sample.step, prev_step);
      EXPECT_GT(sample.simulation_time, 0.0);
      EXPECT_NEAR(sample.control_period, 0.001, 1e-9);
      EXPECT_GE(sample.physics_lag, 0.0);
      EXPECT_GE(sample.command_age, 0.0);
      EXPECT_LE(sample.stamp_ns, sample.read_stamp_ns);
      prev_step = sample.step;
      ++popped;
    }
    EXPECT_GT(popped, 0u);
    EXPECT_EQ(sysid_shm->ring.dropped.load(), 0ULL);
  }

  // Verify healthy diagnostics with the invalid perturbation ignored.
  ASSERT_TRUE(wait_diag([](const DiagStatus & st) {
    return st.level != DiagStatus::ERROR && diag_value(st, "physics_active") == "true" &&
           diag_value(st, "started") == "true";
  })) << last_diag().message;
  EXPECT_NE(diag_value(last_diag(), "applied_command_sequence"), "0");

  // Deactivate clears the active flag in VisualStatePod and joins the physics thread.
  ASSERT_EQ(sys_->on_deactivate(active_state()), CallbackReturn::SUCCESS);
  EXPECT_TRUE(wait_until_no_thread_named("lite6_physics"));
  {
    lite6_interfaces::shm::VisualStatePod vp{};
    uint64_t vseq = 0;
    ASSERT_TRUE(state_shm->visual_state.read(vp, vseq));
    EXPECT_EQ(vp.active, 0U);
  }
  // Inactive hardware accepts but ignores writes (no queueing while physics is stopped).
  EXPECT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::OK);
  ASSERT_TRUE(wait_diag([](const DiagStatus & st) {
    return diag_value(st, "physics_active") == "false";
  }));
  EXPECT_EQ(last_diag().message, "Physics stopped");

  state_shm.close();
  sysid_shm.close();
  perturb_shm.close();
}

// C) Fault::INVALID_COMMAND: a non-finite effort latches the fault for read() and write().
TEST_F(MujocoSystemFixture, NonFiniteEffortLatchesInvalidCommandFault)
{
  ASSERT_NO_FATAL_FAILURE(bring_up_active());
  ASSERT_NO_FATAL_FAILURE(start_physics());
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    ASSERT_TRUE(cmd_ifaces_[3].set_value(bad));
    EXPECT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::ERROR);
    EXPECT_EQ(sys_->read(diag_node_->now(), period_), ReturnType::ERROR);
  }
  ASSERT_TRUE(wait_diag([](const DiagStatus & st) {
    return diag_error_contains(st, "Non-finite effort command");
  })) << last_diag().message;
  // The latch survives a later finite command until the next activation.
  ASSERT_NO_FATAL_FAILURE(set_efforts({0.5, 0.0, 0.0, 0.0, 0.0, 0.0}));
  EXPECT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::ERROR);
}

// D) Fault::COMMAND_OVERFLOW. A starved physics thread cannot drain the 4096-entry command
//    history, so the 4097th outstanding write must fail; the fault latches, stops physics and is
//    cleared only by a new activation. (The former version of this case raced write() against a
//    free-running consumer: on_activate() zeroed the 0.5 Nm set before activation, so physics
//    never left its startup hold and the overflow depended on relative thread speed.)
TEST_F(MujocoSystemFixture, CommandHistoryOverflowLatchesFaultUntilReactivation)
{
  constexpr size_t kCommandHistory = 4096;
  ASSERT_NO_FATAL_FAILURE(bring_up_active());
  ASSERT_NO_FATAL_FAILURE(start_physics());
  // Physics is paced by steady_clock and keeps up, so the queue holds no undue history now.
  size_t accepted = 0;
  bool overflow = false;
  {
    ScopedThreadStarvation starve("lite6_physics");
    if (!starve.engaged()) {
      GTEST_SKIP() << "Physics thread starvation unavailable on this host: " << starve.reason();
    }
    const rclcpp::Time stamp = diag_node_->now();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!overflow && accepted < 50 * kCommandHistory &&
      std::chrono::steady_clock::now() < deadline)
    {
      if (sys_->write(stamp, period_) == ReturnType::ERROR) {
        overflow = true;
      } else {
        ++accepted;
      }
    }
  }
  ASSERT_TRUE(overflow) << "No overflow after " << accepted << " writes";
  // The history starts empty, so at least its full capacity is accepted before the overflow.
  EXPECT_GE(accepted, kCommandHistory);
  ASSERT_TRUE(wait_diag([](const DiagStatus & st) {
    return diag_error_contains(st, "Command history overflow") &&
           diag_value(st, "physics_active") == "false";
  })) << last_diag().message;
  EXPECT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::ERROR);
  EXPECT_EQ(sys_->read(diag_node_->now(), period_), ReturnType::ERROR);

  // A new activation clears the latch, resets the command history and restarts physics.
  ASSERT_EQ(sys_->on_deactivate(active_state()), CallbackReturn::SUCCESS);
  ASSERT_EQ(sys_->on_activate(inactive_state()), CallbackReturn::SUCCESS);
  ASSERT_NO_FATAL_FAILURE(start_physics());
  for (int k = 0; k < 20; ++k) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_EQ(sys_->read(diag_node_->now(), period_), ReturnType::OK);
    ASSERT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::OK);
  }
}

// E) Fault::STALE_STATE. Feedback older than kJointStateStaleTimeoutNs (100 ms) while physics is
//    active must fail read(), latch the fault and stop the simulation instead of serving old data.
TEST_F(MujocoSystemFixture, StarvedPhysicsFeedbackLatchesStaleStateFault)
{
  ASSERT_NO_FATAL_FAILURE(bring_up_active());
  ASSERT_NO_FATAL_FAILURE(start_physics());
  ASSERT_EQ(sys_->read(diag_node_->now(), period_), ReturnType::OK);
  ReturnType starved_read = ReturnType::OK;
  {
    ScopedThreadStarvation starve("lite6_physics");
    if (!starve.engaged()) {
      GTEST_SKIP() << "Physics thread starvation unavailable on this host: " << starve.reason();
    }
    // Four stale timeouts: even an occasional SCHED_IDLE slice cannot catch physics back up.
    busy_wait(std::chrono::milliseconds(400));
    starved_read = sys_->read(diag_node_->now(), period_);
  }
  EXPECT_EQ(starved_read, ReturnType::ERROR);
  ASSERT_TRUE(wait_diag([](const DiagStatus & st) {
    return diag_error_contains(st, "Stale physics feedback");
  })) << last_diag().message;
  EXPECT_EQ(sys_->write(diag_node_->now(), period_), ReturnType::ERROR);
  {
    // The physics thread leaves its loop on the latched fault and then reports inactive physics;
    // it is still idle-class here, so allow it time to be scheduled.
    lite6_interfaces::shm::ShmHandle<lite6_interfaces::shm::StateShmSegment> state_shm;
    ASSERT_TRUE(state_shm.open(false));
    lite6_interfaces::shm::VisualStatePod vp{};
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    do {
      uint64_t vseq = 0;
      ASSERT_TRUE(state_shm->visual_state.read(vp, vseq));
      if (vp.active == 0U) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (std::chrono::steady_clock::now() < deadline);
    EXPECT_EQ(vp.active, 0U) << "Visual state must report stopped physics after a fault";
  }
}

// F) Remaining lifecycle edges: shutdown and error transitions stop physics and are idempotent.
TEST_F(MujocoSystemFixture, ShutdownAndErrorTransitionsStopPhysics)
{
  ASSERT_NO_FATAL_FAILURE(bring_up_active());
  ASSERT_NO_FATAL_FAILURE(start_physics());
  ASSERT_EQ(threads_named("lite6_physics").size(), 1u);
  EXPECT_EQ(sys_->on_error(active_state()), CallbackReturn::SUCCESS);
  EXPECT_TRUE(wait_until_no_thread_named("lite6_physics"));
  EXPECT_EQ(sys_->on_error(active_state()), CallbackReturn::SUCCESS);

  ASSERT_EQ(sys_->on_activate(inactive_state()), CallbackReturn::SUCCESS);
  ASSERT_NO_FATAL_FAILURE(start_physics());
  EXPECT_EQ(sys_->on_shutdown(active_state()), CallbackReturn::SUCCESS);
  EXPECT_TRUE(wait_until_no_thread_named("lite6_physics"));
  EXPECT_EQ(sys_->on_shutdown(inactive_state()), CallbackReturn::SUCCESS);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  const unsigned long pid = static_cast<unsigned long>(::getpid());
  // Keep ROS_DOMAIN_ID strictly within the safe Linux non-ephemeral range [0, 101].
  const std::string domain_id = std::to_string(55UL + (pid % 15UL));
  const std::string shm_ns = "ut_hw_" + std::to_string(pid);
  ::setenv("ROS_DOMAIN_ID", domain_id.c_str(), 1);
  ::setenv("LITE6_SHM_NAMESPACE", shm_ns.c_str(), 1);
  unlink_all_shm();

  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  unlink_all_shm();
  return rc;
}

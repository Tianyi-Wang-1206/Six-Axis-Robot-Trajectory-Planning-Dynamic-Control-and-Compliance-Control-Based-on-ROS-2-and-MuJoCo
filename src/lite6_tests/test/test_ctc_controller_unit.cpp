#include <gtest/gtest.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "controller_interface/controller_interface_params.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lite6_controllers/ctc_controller.hpp"
#include "lite6_interfaces/action/follow_impedance_trajectory.hpp"
#include "lite6_interfaces/msg/controller_status.hpp"
#include "lite6_interfaces/shm_registers.hpp"
#include "lite6_interfaces/srv/controller_command.hpp"
#include "lite6_interfaces/srv/splice_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cerrno>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <time.h>
#include <unistd.h>
#include <vector>

extern "C" {
int lite6_shm_unlink_region(const char * suffix);
}

// ---------------------------------------------------------------------------
// Thread-local heap allocation auditor for verifying zero-allocation 1 kHz RT
// update() paths across all active controller modes.
// ---------------------------------------------------------------------------
namespace
{
thread_local bool g_rt_alloc_audit_enabled = false;
thread_local std::size_t g_rt_alloc_count = 0;

struct ScopedRtAllocAudit
{
  ScopedRtAllocAudit()
  {
    g_rt_alloc_count = 0;
    g_rt_alloc_audit_enabled = true;
  }
  ~ScopedRtAllocAudit() { g_rt_alloc_audit_enabled = false; }
  std::size_t count() const { return g_rt_alloc_count; }
};
}  // namespace

#if defined(__SANITIZE_ADDRESS__)
#define LITE6_TEST_ASAN 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define LITE6_TEST_ASAN 1
#endif
#endif

#if defined(LITE6_TEST_ASAN)
// AddressSanitizer owns malloc/new; replacing them would bypass its allocator. Its allocator
// hooks observe every C, C++ and Eigen allocation instead, so the audit keeps working.
#include <sanitizer/allocator_interface.h>
namespace
{
void count_sanitizer_allocation(const volatile void *, size_t)
{
  if (g_rt_alloc_audit_enabled) { ++g_rt_alloc_count; }
}
void ignore_sanitizer_free(const volatile void *) {}
[[maybe_unused]] const int g_sanitizer_hooks_installed =
  __sanitizer_install_malloc_and_free_hooks(count_sanitizer_allocation, ignore_sanitizer_free);
}  // namespace
#else
// Linux/glibc interposition also sees Eigen and shared-library C allocation paths.
// Calling glibc's underlying entry points avoids recursion through dlsym/malloc.
extern "C" {
void * __libc_malloc(size_t) noexcept;
void * __libc_calloc(size_t, size_t) noexcept;
void * __libc_realloc(void *, size_t) noexcept;
void * __libc_memalign(size_t, size_t) noexcept;
void __libc_free(void *) noexcept;
void * malloc(size_t size) noexcept
{
  if (g_rt_alloc_audit_enabled) { ++g_rt_alloc_count; }
  return __libc_malloc(size);
}
void * calloc(size_t n, size_t size) noexcept
{
  if (g_rt_alloc_audit_enabled) { ++g_rt_alloc_count; }
  return __libc_calloc(n, size);
}
void * realloc(void * ptr, size_t size) noexcept
{
  if (g_rt_alloc_audit_enabled) { ++g_rt_alloc_count; }
  return __libc_realloc(ptr, size);
}
void free(void * ptr) noexcept { __libc_free(ptr); }
void * aligned_alloc(size_t alignment, size_t size) noexcept
{
  if (g_rt_alloc_audit_enabled) { ++g_rt_alloc_count; }
  return __libc_memalign(alignment, size);
}
void * memalign(size_t alignment, size_t size) noexcept
{
  return aligned_alloc(alignment, size);
}
int posix_memalign(void ** ptr, size_t alignment, size_t size) noexcept
{
  if (alignment < sizeof(void *) || (alignment & (alignment - 1)) != 0) { return EINVAL; }
  void * result = aligned_alloc(alignment, size);
  if (!result) { return ENOMEM; }
  *ptr = result;
  return 0;
}
}

__attribute__((noinline)) void * operator new(std::size_t sz)
{
  if (g_rt_alloc_audit_enabled) {
    ++g_rt_alloc_count;
  }
  if (sz == 0) {
    sz = 1;
  }
  void * p = std::malloc(sz);
  if (!p) {
    throw std::bad_alloc();
  }
  return p;
}

__attribute__((noinline)) void * operator new[](std::size_t sz)
{
  return ::operator new(sz);
}

__attribute__((noinline)) void * operator new(std::size_t sz, std::align_val_t al)
{
  if (g_rt_alloc_audit_enabled) {
    ++g_rt_alloc_count;
  }
  const std::size_t align = std::max<std::size_t>(static_cast<std::size_t>(al), sizeof(void *));
  const std::size_t padded = ((std::max<std::size_t>(sz, 1) + align - 1) / align) * align;
  void * p = std::aligned_alloc(align, padded);
  if (!p) {
    throw std::bad_alloc();
  }
  return p;
}

__attribute__((noinline)) void * operator new[](std::size_t sz, std::align_val_t al)
{
  return ::operator new(sz, al);
}

__attribute__((noinline)) void operator delete(void * p) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete[](void * p) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete(void * p, std::size_t) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete[](void * p, std::size_t) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete(void * p, std::align_val_t) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete[](void * p, std::align_val_t) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete(void * p, std::size_t, std::align_val_t) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete[](void * p, std::size_t, std::align_val_t) noexcept { std::free(p); }
#endif  // LITE6_TEST_ASAN

namespace
{

using lite6_controllers::Lite6CTCController;
using CS = lite6_interfaces::msg::ControllerStatus;
using CmdSrv = lite6_interfaces::srv::ControllerCommand;
using SpliceSrv = lite6_interfaces::srv::SpliceJointTrajectory;
using FJT = control_msgs::action::FollowJointTrajectory;
using FIT = lite6_interfaces::action::FollowImpedanceTrajectory;

// Build a smooth C^2 quintic 1 kHz point-to-point JointTrajectory from q0 to q1 over duration_sec.
FJT::Goal make_quintic_fjt(
  const std::array<double, 6> & q0,
  const std::array<double, 6> & q1,
  double duration_sec,
  double effort_ff_j0_peak = 0.0)
{
  FJT::Goal g;
  g.trajectory.joint_names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  const int n_steps = std::max(2, static_cast<int>(std::llround(duration_sec * 1000.0)));
  const double T = n_steps * 0.001;
  g.trajectory.points.reserve(static_cast<size_t>(n_steps) + 1);
  for (int k = 0; k <= n_steps; ++k) {
    const double t = k * 0.001;
    const double u = t / T;
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double u4 = u3 * u;
    const double u5 = u4 * u;
    const double s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
    const double sd = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / T;
    const double sdd = (60.0 * u - 180.0 * u2 + 120.0 * u3) / (T * T);
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.time_from_start = rclcpp::Duration::from_seconds(t);
    pt.positions.resize(6);
    pt.velocities.resize(6);
    pt.accelerations.resize(6);
    for (size_t j = 0; j < 6; ++j) {
      const double dq = q1[j] - q0[j];
      pt.positions[j] = q0[j] + dq * s;
      pt.velocities[j] = (k == 0 || k == n_steps) ? 0.0 : dq * sd;
      pt.accelerations[j] = (k == 0 || k == n_steps) ? 0.0 : dq * sdd;
    }
    if (effort_ff_j0_peak != 0.0) {
      pt.effort.assign(6, 0.0);
      // Smooth bell that vanishes at endpoints so final effort == 0.
      pt.effort[0] = (k == 0 || k == n_steps) ? 0.0 : (effort_ff_j0_peak * std::sin(M_PI * u));
    }
    g.trajectory.points.push_back(std::move(pt));
  }
  return g;
}

// Build a smooth C^2 quintic 1 kHz FollowImpedanceTrajectory goal from q0 to q1.
FIT::Goal make_quintic_fit(
  const std::array<double, 6> & q0,
  const std::array<double, 6> & q1,
  double duration_sec,
  uint8_t end_behavior,
  const std::array<double, 6> & wrench_ff = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
  uint64_t expected_epoch = 0)
{
  FIT::Goal g;
  g.joint_names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  g.transition_time = 0.05;
  g.expected_controller_epoch = expected_epoch;
  g.end_behavior = end_behavior;
  const int n_steps = std::max(2, static_cast<int>(std::llround(duration_sec * 1000.0)));
  const double T = n_steps * 0.001;
  g.points.reserve(static_cast<size_t>(n_steps) + 1);
  for (int k = 0; k <= n_steps; ++k) {
    const double t = k * 0.001;
    const double u = t / T;
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double u4 = u3 * u;
    const double u5 = u4 * u;
    const double s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
    const double sd = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / T;
    const double sdd = (60.0 * u - 180.0 * u2 + 120.0 * u3) / (T * T);
    lite6_interfaces::msg::ImpedanceTrajectoryPoint pt;
    pt.time_from_start = rclcpp::Duration::from_seconds(t);
    for (size_t j = 0; j < 6; ++j) {
      const double dq = q1[j] - q0[j];
      pt.positions[j] = q0[j] + dq * s;
      pt.velocities[j] = (k == 0 || k == n_steps) ? 0.0 : dq * sd;
      pt.accelerations[j] = (k == 0 || k == n_steps) ? 0.0 : dq * sdd;
    }
    pt.translation_stiffness = {250.0, 250.0, 250.0};
    pt.translation_damping = {0.8, 0.8, 0.8};
    pt.rotation_stiffness = {12.0, 12.0, 12.0};
    pt.rotation_damping = {0.8, 0.8, 0.8};
    pt.nullspace_damping = 0.5;
    pt.nullspace_stiffness = 0.0;
    pt.wrench_ff = wrench_ff;
    g.points.push_back(std::move(pt));
  }
  return g;
}

class CtcHarnessFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    lite6_shm_unlink_region("state");

    const auto desc = ament_index_cpp::get_package_share_directory("lite6_description");
    pinocchio::urdf::buildModel(desc + "/urdf/lite6.urdf", pin_model_);
    pin_data_ = pinocchio::Data(pin_model_);

    q_state_ = {0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
    dq_state_.fill(0.0);
    g_pos_ = {-0.0081, 0.0081};
    g_vel_ = {0.0, 0.0};
    tau_cmd_.fill(0.0);

    ctrl_ = std::make_unique<Lite6CTCController>();
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "ctc_controller";
    params.update_rate = 1000;
    params.controller_manager_update_rate = 1000;
    ASSERT_EQ(ctrl_->init(params), controller_interface::return_type::OK);

    // Explicitly set deterministic known parameters matching ros2_controllers.yaml.
    auto node = ctrl_->get_node();
    const auto set_results = node->set_parameters({
      rclcpp::Parameter("kp", std::vector<double>{3000, 3000, 3000, 3000, 3000, 3000}),
      rclcpp::Parameter("kv", std::vector<double>{100, 100, 100, 100, 100, 100}),
      rclcpp::Parameter("ki", std::vector<double>{5000, 5000, 3500, 1750, 750, 400}),
      rclcpp::Parameter("antiwindup_gain", std::vector<double>{10, 10, 10, 10, 10, 10}),
      rclcpp::Parameter("integral_max_effort", std::vector<double>{12.5, 12.5, 8.5, 4.25, 1.75, 0.9}),
      rclcpp::Parameter("friction_v_nominal", std::vector<double>{1.0, 1.0, 0.5, 0.2, 0.1, 0.05}),
      rclcpp::Parameter("friction_c_nominal", std::vector<double>{1.5, 1.5, 1.0, 0.5, 0.2, 0.1}),
      rclcpp::Parameter("armature", std::vector<double>{0.1, 0.1, 0.1, 0.1, 0.1, 0.1}),
      rclcpp::Parameter("max_effort", std::vector<double>{50, 50, 32, 32, 32, 20}),
      rclcpp::Parameter("tanh_slope", 300.0),
    });
    for (const auto & r : set_results) {
      ASSERT_TRUE(r.successful) << r.reason;
    }

    ASSERT_EQ(
      ctrl_->configure().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

    bind_interfaces();
    ASSERT_EQ(
      ctrl_->get_node()->activate().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    client_node_ = std::make_shared<rclcpp::Node>("ctc_test_client_" + std::to_string(++counter_));
    cmd_cli_ = client_node_->create_client<CmdSrv>("/ctc_controller/command");
    splice_cli_ = client_node_->create_client<SpliceSrv>("/ctc_controller/splice_joint_trajectory");
    fjt_cli_ = rclcpp_action::create_client<FJT>(client_node_, "/ctc_controller/follow_joint_trajectory");
    fit_cli_ = rclcpp_action::create_client<FIT>(client_node_, "/ctc_controller/follow_impedance_trajectory");
    status_sub_ = client_node_->create_subscription<CS>(
      "/ctc_controller/status", rclcpp::QoS(10),
      [this](const CS::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(status_mtx_);
        last_status_ = *msg;
        has_status_ = true;
      });

    start_executor();

    ASSERT_TRUE(cmd_cli_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(splice_cli_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(fjt_cli_->wait_for_action_server(std::chrono::seconds(2)));
    ASSERT_TRUE(fit_cli_->wait_for_action_server(std::chrono::seconds(2)));

    // Wait for status topic discovery before pumping initial cycles.
    const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (status_sub_->get_publisher_count() == 0 &&
           std::chrono::steady_clock::now() < disc_end)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_GT(status_sub_->get_publisher_count(), 0u);
    step_rt(5);
  }

  void TearDown() override
  {
    RecordProperty("audited_update_count", std::to_string(audited_updates_));
    RecordProperty("max_update_thread_cpu_us", std::to_string(max_cpu_ns_ / 1000.0));
    RecordProperty("max_update_wall_us", std::to_string(max_wall_ns_ / 1000.0));
    // CPU time checks computation cost; wall time is retained separately for host jitter analysis.
    const char * budget_env = std::getenv("LITE6_TEST_UPDATE_CPU_BUDGET_US");
    char * budget_end = nullptr;
    const double budget_us = budget_env ? std::strtod(budget_env, &budget_end) : 1000.0;
    EXPECT_TRUE(std::isfinite(budget_us) && budget_us > 0.0 &&
      (!budget_env || (budget_end != budget_env && *budget_end == '\0')));
    EXPECT_LE(max_cpu_ns_ / 1000.0, budget_us);
    stop_executor();
    if (ctrl_) {
      ctrl_->get_node()->deactivate();
      ctrl_->get_node()->cleanup();
      ctrl_->release_interfaces();
    }
    client_node_.reset();
    ctrl_.reset();
    cmd_ifaces_.clear();
    state_ifaces_.clear();
    lite6_shm_unlink_region("state");
  }

  void start_executor()
  {
    exec_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
    exec_->add_node(ctrl_->get_node()->get_node_base_interface());
    exec_->add_node(client_node_);
    spin_thread_ = std::thread([this]() { exec_->spin(); });
    const auto spin_wait_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!exec_->is_spinning() && std::chrono::steady_clock::now() < spin_wait_end) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(exec_->is_spinning());
  }

  void stop_executor()
  {
    if (exec_) {
      exec_->cancel();
    }
    if (spin_thread_.joinable()) {
      const auto cancel_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (exec_ && exec_->is_spinning() && std::chrono::steady_clock::now() < cancel_deadline) {
        exec_->cancel();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      spin_thread_.join();
    }
    exec_.reset();
  }

  void bind_interfaces()
  {
    ctrl_->release_interfaces();

    const std::array<std::string, 6> names{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    std::vector<hardware_interface::LoanedCommandInterface> cmds;
    std::vector<hardware_interface::LoanedStateInterface> states;

    cmd_ifaces_.clear();
    state_ifaces_.clear();
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    for (size_t i = 0; i < 6; ++i) {
      auto ci = std::make_shared<hardware_interface::CommandInterface>(names[i], "effort", &tau_cmd_[i]);
      cmd_ifaces_.push_back(ci);
      cmds.emplace_back(ci, nullptr);
    }
    for (size_t i = 0; i < 6; ++i) {
      auto si = std::make_shared<hardware_interface::StateInterface>(names[i], "position", &q_state_[i]);
      state_ifaces_.push_back(si);
      states.emplace_back(si);
    }
    for (size_t i = 0; i < 6; ++i) {
      auto si = std::make_shared<hardware_interface::StateInterface>(names[i], "velocity", &dq_state_[i]);
      state_ifaces_.push_back(si);
      states.emplace_back(si);
    }
    const std::array<std::string, 2> gnames{"gripper_left_finger", "gripper_right_finger"};
    for (size_t i = 0; i < 2; ++i) {
      auto sp = std::make_shared<hardware_interface::StateInterface>(gnames[i], "position", &g_pos_[i]);
      auto sv = std::make_shared<hardware_interface::StateInterface>(gnames[i], "velocity", &g_vel_[i]);
      state_ifaces_.push_back(sp);
      state_ifaces_.push_back(sv);
      states.emplace_back(sp);
      states.emplace_back(sv);
    }
#pragma GCC diagnostic pop
    ctrl_->assign_interfaces(std::move(cmds), std::move(states));
  }

  controller_interface::return_type step_rt(int cycles = 1, double dt_sec = 0.001)
  {
    controller_interface::return_type last = controller_interface::return_type::OK;
    const auto dt = rclcpp::Duration::from_seconds(dt_sec);
    for (int k = 0; k < cycles; ++k) {
      sim_time_ns_ += static_cast<int64_t>(std::llround(std::max(0.0, dt_sec) * 1e9));
      last = ctrl_->update(rclcpp::Time(sim_time_ns_, RCL_ROS_TIME), dt);
    }
    return last;
  }

  controller_interface::return_type step_rt_audited()
  {
    controller_interface::return_type result;
    size_t count;
    timespec cpu_start{}, cpu_end{};
    ::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_start);
    const auto wall_start = std::chrono::steady_clock::now();
    {
      ScopedRtAllocAudit audit;
      result = step_rt(1);
      count = audit.count();
    }
    const auto wall_end = std::chrono::steady_clock::now();
    ::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_end);
    const int64_t cpu_ns = (cpu_end.tv_sec - cpu_start.tv_sec) * 1000000000LL + cpu_end.tv_nsec - cpu_start.tv_nsec;
    max_cpu_ns_ = std::max(max_cpu_ns_, cpu_ns);
    max_wall_ns_ = std::max(max_wall_ns_, static_cast<int64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(wall_end - wall_start).count()));
    ++audited_updates_;
    EXPECT_EQ(count, 0u) << "RT update allocated on the control thread";
    return result;
  }

  CmdSrv::Response::SharedPtr send_cmd_pumped(const CmdSrv::Request::SharedPtr & req)
  {
    auto fut = cmd_cli_->async_send_request(req);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      step_rt(1);
      if (fut.wait_for(std::chrono::milliseconds(1)) == std::future_status::ready) {
        return fut.get();
      }
    }
    return nullptr;
  }

  SpliceSrv::Response::SharedPtr send_splice_pumped(
    const SpliceSrv::Request::SharedPtr & req,
    const std::function<void()> & per_cycle = {})
  {
    auto fut = splice_cli_->async_send_request(req);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      if (per_cycle) {
        per_cycle();
      } else {
        step_rt(1);
      }
      if (fut.wait_for(std::chrono::milliseconds(1)) == std::future_status::ready) {
        return fut.get();
      }
    }
    return nullptr;
  }

  bool wait_status(uint8_t expected_mode, CS & out_status, int timeout_ms = 2000)
  {
    {
      std::lock_guard<std::mutex> lk(status_mtx_);
      has_status_ = false;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
      step_rt(25);
      {
        std::lock_guard<std::mutex> lk(status_mtx_);
        if (has_status_ && (expected_mode == CS::MODE_UNKNOWN || last_status_.mode == expected_mode)) {
          out_status = last_status_;
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  }

  // Pumps RT until a status names goal_id as the most recently finished rigid goal.
  bool wait_finished_record(
    const rclcpp_action::GoalUUID & goal_id, CS & out_status, int timeout_ms = 2000)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
      step_rt(5);
      {
        std::lock_guard<std::mutex> lk(status_mtx_);
        if (has_status_ && last_status_.finished_trajectory_id == goal_id) {
          out_status = last_status_;
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  }

  void clear_estop_stationary()
  {
    dq_state_.fill(0.0);
    auto req = std::make_shared<CmdSrv::Request>();
    req->command = CmdSrv::Request::CMD_CLEAR_ESTOP;
    auto resp = send_cmd_pumped(req);
    ASSERT_TRUE(resp && resp->accepted) << "Failed to clear E-STOP";
    EXPECT_EQ(resp->current_mode, CS::MODE_NORMAL);
  }

  int64_t max_cpu_ns_ = 0;
  int64_t max_wall_ns_ = 0;
  size_t audited_updates_ = 0;
  static std::atomic<int> counter_;
  int64_t sim_time_ns_ = 1'000'000'000LL;
  pinocchio::Model pin_model_;
  pinocchio::Data pin_data_;
  std::array<double, 6> q_state_{};
  std::array<double, 6> dq_state_{};
  std::array<double, 2> g_pos_{};
  std::array<double, 2> g_vel_{};
  std::array<double, 6> tau_cmd_{};
  std::vector<hardware_interface::CommandInterface::SharedPtr> cmd_ifaces_;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_ifaces_;
  std::unique_ptr<Lite6CTCController> ctrl_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp::Client<CmdSrv>::SharedPtr cmd_cli_;
  rclcpp::Client<SpliceSrv>::SharedPtr splice_cli_;
  rclcpp_action::Client<FJT>::SharedPtr fjt_cli_;
  rclcpp_action::Client<FIT>::SharedPtr fit_cli_;
  rclcpp::Subscription<CS>::SharedPtr status_sub_;
  std::mutex status_mtx_;
  CS last_status_;
  bool has_status_ = false;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> exec_;
  std::thread spin_thread_;
};

std::atomic<int> CtcHarnessFixture::counter_{0};

// ---------------------------------------------------------------------------
// 1. Exact NORMAL-Mode CTC Law, dt<=0 Guard, Torque-Domain Integrator,
//    Saturation Clamping, Back-Calculation Anti-Windup & Shadow SHM
// ---------------------------------------------------------------------------
TEST_F(CtcHarnessFixture, NormalModeControlLawIntegratorAntiWindupAndShadowShm)
{
  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);

  Eigen::Matrix<double, 8, 1> Q, V, A;
  Q << q_state_[0], q_state_[1], q_state_[2], q_state_[3], q_state_[4], q_state_[5], g_pos_[0], g_pos_[1];
  V.setZero();
  A.setZero();
  pinocchio::rnea(pin_model_, pin_data_, Q, V, A);
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(tau_cmd_[static_cast<size_t>(i)], pin_data_.tau[i], 1e-9) << "joint " << i + 1;
  }

  // dt <= 0 guard: update() must return OK without mutating tau_cmd_.
  const auto tau_before_zero_dt = tau_cmd_;
  EXPECT_EQ(step_rt(1, 0.0), controller_interface::return_type::OK);
  EXPECT_EQ(step_rt(1, -0.001), controller_interface::return_type::OK);
  EXPECT_EQ(tau_cmd_, tau_before_zero_dt);

  // Inject known position & velocity perturbation e2 = +0.01 rad, dq2 = -0.1 rad/s on joint2.
  const double dq2_meas = -0.1;
  const double e2 = 0.01;
  q_state_[1] -= e2;
  dq_state_[1] = dq2_meas;

  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);

  Q[1] = q_state_[1];
  V[1] = dq2_meas;
  const double a_d2 = 3000.0 * e2 + 100.0 * (-dq2_meas);
  A[1] = a_d2;
  pinocchio::rnea(pin_model_, pin_data_, Q, V, A);
  const double tau2_cycle0 = std::clamp(pin_data_.tau[1] + 0.1 * a_d2, -50.0, 50.0);
  EXPECT_NEAR(tau_cmd_[1], tau2_cycle0, 1e-8);

  // Torque-domain integrator accumulation: at constant e2 = 0.01 rad with ki[1] = 5000 and dt = 1 ms,
  // integral_effort_[1] increases by +0.05 Nm/cycle (already updated once at end of cycle 0!).
  dq_state_[1] = 0.0;
  V[1] = 0.0;
  const double a_d2_static = 3000.0 * e2;
  A[1] = a_d2_static;
  pinocchio::rnea(pin_model_, pin_data_, Q, V, A);
  const double tau2_base = pin_data_.tau[1] + 0.1 * a_d2_static;
  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
  EXPECT_NEAR(tau_cmd_[1], tau2_base + 0.05, 1e-6);  // 1 cycle of integration
  ASSERT_EQ(step_rt(20), controller_interface::return_type::OK);
  EXPECT_NEAR(tau_cmd_[1], tau2_base + 21.0 * 0.05, 1e-5);

  // Integrator saturation clamping at integral_max_effort_[1] = 12.5 Nm:
  // use a smaller error e2 = 0.005 rad (so total torque stays well below max_effort 50 Nm)
  // and run 600 cycles -> integral clamps cleanly to exactly +12.5 Nm.
  q_state_[1] = 0.35 - 0.005;
  ASSERT_EQ(step_rt(600), controller_interface::return_type::OK);
  // Restore e2 = 0 -> residual torque above gravity equals exact clamped integral (+12.5 Nm).
  q_state_[1] = 0.35;
  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
  Q[1] = 0.35;
  A[1] = 0.0;
  pinocchio::rnea(pin_model_, pin_data_, Q, V, A);
  EXPECT_NEAR(tau_cmd_[1] - pin_data_.tau[1], 12.5, 1e-6);

  // Back-calculation anti-windup under actuator saturation:
  // Push large positive error e2 = +0.10 rad -> pre-clamp effort > +50 Nm -> sat_delta < 0 ->
  // antiwindup_gain_ * sat_delta unwinds integral_effort_[1] strictly below +12.5 Nm!
  q_state_[1] = 0.35 - 0.10;
  ASSERT_EQ(step_rt(30), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(tau_cmd_[1], 50.0);  // actuator saturated
  q_state_[1] = 0.35;
  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
  const double unwound_integral = tau_cmd_[1] - pin_data_.tau[1];
  EXPECT_LT(unwound_integral, 12.4) << "Back-calculation anti-windup must reduce saturated integrator";

  // Verify ShadowStatePod in POSIX SHM carries q_target (the original stationary hold).
  lite6_interfaces::shm::ShmHandle<lite6_interfaces::shm::StateShmSegment> shm;
  ASSERT_TRUE(shm.open(false));
  lite6_interfaces::shm::ShadowStatePod spod{};
  uint64_t seq = 0;
  ASSERT_TRUE(shm->shadow_state.read(spod, seq));
  EXPECT_EQ(spod.valid, 1U);
  EXPECT_NEAR(spod.position[1], 0.35, 1e-12);
}

// ---------------------------------------------------------------------------
// 2. Payload Smoothing vs Exact Pinocchio RNEA, True Bumpless Handover
//    (Preloaded Integrator), and SYS_ID Interlock
// ---------------------------------------------------------------------------
TEST_F(CtcHarnessFixture, DynamicPayloadSmoothingBumplessHandoverAndSysIdBlock)
{
  // A) Measure baseline stationary gravity torque BEFORE issuing CMD_SET_PAYLOAD.
  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
  const double tau_j2_zero_payload = tau_cmd_[1];

  // Independent Pinocchio prediction with 0.50 kg payload at TCP [0, 0, 0.05].
  pinocchio::Model payload_model = pin_model_;
  const auto j6_id = payload_model.getJointId("joint6");
  const auto eef_fid = payload_model.getFrameId("link_eef");
  const pinocchio::SE3 eef_to_j6 = payload_model.frames[eef_fid].placement;
  const Eigen::Vector3d c_link6 = eef_to_j6.act(Eigen::Vector3d(0.0, 0.0, 0.05));
  const double r_gyr = 0.025;
  const Eigen::Matrix3d I_com = Eigen::Vector3d::Constant(0.50 * r_gyr * r_gyr).asDiagonal();
  payload_model.inertias[j6_id] =
    payload_model.inertias[j6_id] + pinocchio::Inertia(0.50, c_link6, I_com);
  pinocchio::Data payload_data(payload_model);
  Eigen::Matrix<double, 8, 1> Q;
  Q << q_state_[0], q_state_[1], q_state_[2], q_state_[3], q_state_[4], q_state_[5], g_pos_[0], g_pos_[1];
  const double expected_tau_j2_payload =
    pinocchio::computeGeneralizedGravity(payload_model, payload_data, Q)[1];
  const double expected_dg2 = expected_tau_j2_payload - tau_j2_zero_payload;
  ASSERT_GT(std::abs(expected_dg2), 0.5);

  // Apply 0.50 kg payload from zero integrator -> after 300 cycles, tau_cmd_ matches exact RNEA!
  auto req = std::make_shared<CmdSrv::Request>();
  req->command = CmdSrv::Request::CMD_SET_PAYLOAD;
  req->payload_mass = 0.50;
  req->payload_com_tcp = {0.0, 0.0, 0.05};
  auto resp = send_cmd_pumped(req);
  ASSERT_TRUE(resp && resp->accepted);

  // While payload is nonzero, CMD_ENTER_SYSID MUST be rejected (ACK_REJECTED_STATE).
  auto sysid_req = std::make_shared<CmdSrv::Request>();
  sysid_req->command = CmdSrv::Request::CMD_ENTER_SYSID;
  auto sysid_resp = send_cmd_pumped(sysid_req);
  ASSERT_NE(sysid_resp, nullptr);
  EXPECT_FALSE(sysid_resp->accepted);
  EXPECT_EQ(sysid_resp->ack_result, CmdSrv::Response::ACK_REJECTED_STATE);

  ASSERT_EQ(step_rt(350), controller_interface::return_type::OK);
  EXPECT_NEAR(tau_cmd_[1], expected_tau_j2_payload, 1e-4);

  // Reset payload to 0 kg first, then test genuine BUMPLESS GRAVITY-TO-INTEGRATOR HANDOVER:
  // preload integral_effort_[1] with the same sign as expected_dg2 (magnitude 4.0 Nm > |dg2|).
  req->payload_mass = 0.0;
  req->payload_com_tcp = {0.0, 0.0, 0.0};
  resp = send_cmd_pumped(req);
  ASSERT_TRUE(resp && resp->accepted);
  ASSERT_EQ(step_rt(350), controller_interface::return_type::OK);
  EXPECT_NEAR(tau_cmd_[1], tau_j2_zero_payload, 1e-4);

  const double sign_dg = (expected_dg2 >= 0.0) ? 1.0 : -1.0;
  // Error e2 = sign_dg * 0.008 rad -> +40 Nm/s -> 100 cycles = 4.0 Nm integral.
  q_state_[1] = 0.35 - sign_dg * 0.008;
  ASSERT_EQ(step_rt(100), controller_interface::return_type::OK);
  q_state_[1] = 0.35;
  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
  const double tau_preloaded = tau_cmd_[1];
  EXPECT_NEAR(tau_preloaded - tau_j2_zero_payload, sign_dg * 4.0, 0.05);

  // Now apply 0.50 kg payload while integral_effort_ already carries the load ->
  // total output torque must remain bumplessly invariant across the entire smoothing transient!
  req->payload_mass = 0.50;
  req->payload_com_tcp = {0.0, 0.0, 0.05};
  resp = send_cmd_pumped(req);
  ASSERT_TRUE(resp && resp->accepted);
  for (int k = 0; k < 350; ++k) {
    ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    EXPECT_NEAR(tau_cmd_[1], tau_preloaded, 1e-4) << "Bumpless handover violated at cycle " << k;
  }

  // Clear payload back to 0 kg -> CMD_ENTER_SYSID now succeeds.
  req->payload_mass = 0.0;
  req->payload_com_tcp = {0.0, 0.0, 0.0};
  resp = send_cmd_pumped(req);
  ASSERT_TRUE(resp && resp->accepted);
  ASSERT_EQ(step_rt(350), controller_interface::return_type::OK);

  sysid_resp = send_cmd_pumped(sysid_req);
  ASSERT_TRUE(sysid_resp && sysid_resp->accepted);
  EXPECT_EQ(sysid_resp->current_mode, CS::MODE_SYSID);
}

// ---------------------------------------------------------------------------
// 3. Compliance Modes (Joint/Cartesian/Teach), Torque Slew, Recapture,
//    Unilateral Soft-Limit Wall, COMPLIANCE_STOPPING, Safety E-STOPs & Reactivation
// ---------------------------------------------------------------------------
TEST_F(CtcHarnessFixture, ComplianceModesTeachStoppingSoftLimitsAndReactivation)
{
  // A) Enter JOINT_IMPEDANCE, verify entry torque slew-rate limiting, exact -4.0 Nm spring,
  //    recapture, unilateral soft-limit wall, and hard position-limit E-STOP.
  auto req = std::make_shared<CmdSrv::Request>();
  req->command = CmdSrv::Request::CMD_ENTER_JOINT_IMPEDANCE;
  req->compliance.joint_stiffness = 40.0;
  req->compliance.joint_damping = 4.0;
  auto resp = send_cmd_pumped(req);
  ASSERT_TRUE(resp && resp->accepted);
  EXPECT_EQ(resp->current_mode, CS::MODE_JOINT_IMPEDANCE);

  // Immediately inject a large spring jump during the 0.25 s entry slew window (slew_rate = 120 Nm/s
  // -> max 0.12 Nm/cycle). Verify single-cycle change is slew-clamped!
  const double tau_j1_entry = tau_cmd_[0];
  q_state_[0] += 0.25;  // unslewed spring torque = -10.0 Nm
  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
  EXPECT_LE(std::abs(tau_cmd_[0] - tau_j1_entry), 0.12 + 1e-6);
  q_state_[0] -= 0.25;

  // Finish entry slew window and verify exact -4.0 Nm restoring spring torque.
  ASSERT_EQ(step_rt(350), controller_interface::return_type::OK);
  const double tau_j1_eq = tau_cmd_[0];
  q_state_[0] += 0.1;
  ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
  EXPECT_NEAR(tau_cmd_[0] - tau_j1_eq, -4.0, 1e-9);

  // CMD_UPDATE_COMPLIANCE_SETTINGS with recapture = true resets equilibrium to deflected pose!
  auto upd = std::make_shared<CmdSrv::Request>();
  upd->command = CmdSrv::Request::CMD_UPDATE_COMPLIANCE_SETTINGS;
  upd->compliance.joint_stiffness = 40.0;
  upd->compliance.joint_damping = 4.0;
  upd->compliance.recapture = true;
  auto upd_resp = send_cmd_pumped(upd);
  ASSERT_TRUE(upd_resp && upd_resp->accepted);
  ASSERT_EQ(step_rt(350), controller_interface::return_type::OK);
  EXPECT_NEAR(tau_cmd_[0] - tau_j1_eq, 0.0, 1e-6);
  q_state_[0] -= 0.1;
  upd->compliance.recapture = true;
  ASSERT_TRUE(send_cmd_pumped(upd)->accepted);
  ASSERT_EQ(step_rt(350), controller_interface::return_type::OK);

  // Unilateral soft-limit wall check on joint2 (upperPositionLimit[1] ~ 2.61799 rad,
  // soft_limit_margin = 0.15, soft_limit_stiffness = 80, soft_limit_damping = 5).
  // First recapture equilibrium just inside the soft margin so torque stays unsaturated.
  {
    const double hi_soft = pin_model_.upperPositionLimit[1] - 0.15;
    const double pen = 0.05;
    const double q2_saved = q_state_[1];
    q_state_[1] = hi_soft - 0.05;
    dq_state_[1] = 0.0;
    upd->compliance.recapture = true;
    ASSERT_TRUE(send_cmd_pumped(upd)->accepted);
    ASSERT_EQ(step_rt(500), controller_interface::return_type::OK);

    q_state_[1] = hi_soft + pen;
    dq_state_[1] = 0.0;
    ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    const double tau_wall_static = tau_cmd_[1];

    // Moving outward (dq > 0) adds wall damping (-5*dq) on top of joint damping (-4*dq) -> -9*dq.
    dq_state_[1] = 0.2;
    ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    const double tau_outward = tau_cmd_[1];
    EXPECT_NEAR(tau_outward - tau_wall_static, -(4.0 + 5.0) * 0.2, 1e-9);

    // Escaping inward (dq < 0) does NOT incur unilateral wall damping -> only joint damping (-4*dq).
    dq_state_[1] = -0.2;
    ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    const double tau_inward = tau_cmd_[1];
    EXPECT_NEAR(tau_inward - tau_wall_static, -4.0 * (-0.2), 1e-9);

    // Hard position limit violation (> upperPositionLimit + 0.01) latches ESTOP_COMPLIANCE_POSITION_LIMIT!
    dq_state_[1] = 0.0;
    q_state_[1] = pin_model_.upperPositionLimit[1] + 0.02;
    ASSERT_EQ(step_rt(2), controller_interface::return_type::OK);
    CS st_pos;
    ASSERT_TRUE(wait_status(CS::MODE_ESTOP, st_pos));
    EXPECT_EQ(st_pos.estop_reason, CS::ESTOP_COMPLIANCE_POSITION_LIMIT);
    EXPECT_EQ(st_pos.estop_joint, 1);

    q_state_[1] = q2_saved;
    clear_estop_stationary();
  }

  // B) CARTESIAN_IMPEDANCE: nullspace_stiffness != 0 rejection, passivity, and saturation timeout.
  {
    auto bad_cart = std::make_shared<CmdSrv::Request>();
    bad_cart->command = CmdSrv::Request::CMD_ENTER_CARTESIAN_IMPEDANCE;
    bad_cart->compliance.nullspace_stiffness = 5.0;
    auto bad_resp = send_cmd_pumped(bad_cart);
    ASSERT_NE(bad_resp, nullptr);
    EXPECT_FALSE(bad_resp->accepted);
    EXPECT_EQ(bad_resp->ack_result, CmdSrv::Response::ACK_REJECTED_INVALID_ARG);

    auto cart_req = std::make_shared<CmdSrv::Request>();
    cart_req->command = CmdSrv::Request::CMD_ENTER_CARTESIAN_IMPEDANCE;
    cart_req->compliance.translation_stiffness = 300.0;
    cart_req->compliance.translation_damping = 0.8;
    cart_req->compliance.rotation_stiffness = 15.0;
    cart_req->compliance.rotation_damping = 0.8;
    cart_req->compliance.nullspace_damping = 2.0;
    cart_req->compliance.nullspace_stiffness = 0.0;
    auto cart_resp = send_cmd_pumped(cart_req);
    ASSERT_TRUE(cart_resp && cart_resp->accepted);
    EXPECT_EQ(cart_resp->current_mode, CS::MODE_CARTESIAN_IMPEDANCE);
    ASSERT_EQ(step_rt(350), controller_interface::return_type::OK);

    // Passive damping power check under velocity perturbation at equilibrium: dq^T * (tau - g) < 0.
    Eigen::Matrix<double, 8, 1> Q;
    Q << q_state_[0], q_state_[1], q_state_[2], q_state_[3], q_state_[4], q_state_[5], g_pos_[0], g_pos_[1];
    const Eigen::Matrix<double, 6, 1> g_vec =
      pinocchio::computeGeneralizedGravity(pin_model_, pin_data_, Q).head<6>();
    dq_state_ = {0.2, -0.15, 0.25, -0.3, 0.1, -0.2};
    ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    double power = 0.0;
    for (int i = 0; i < 6; ++i) {
      power += dq_state_[static_cast<size_t>(i)] * (tau_cmd_[static_cast<size_t>(i)] - g_vec[i]);
    }
    EXPECT_LT(power, 0.0) << "Cartesian impedance damping must dissipate kinetic energy";
    dq_state_.fill(0.0);

    // Compliance saturation timeout (> 1.0 s continuous saturation) -> ESTOP_COMPLIANCE_SATURATION.
    // Set high stiffness and deflect joint1 substantially so |tau_cmd| > max_effort.
    auto stiff_req = std::make_shared<CmdSrv::Request>();
    stiff_req->command = CmdSrv::Request::CMD_UPDATE_COMPLIANCE_SETTINGS;
    stiff_req->compliance.translation_stiffness = 1000.0;
    stiff_req->compliance.translation_damping = 0.8;
    stiff_req->compliance.rotation_stiffness = 50.0;
    stiff_req->compliance.rotation_damping = 0.8;
    stiff_req->compliance.nullspace_damping = 2.0;
    ASSERT_TRUE(send_cmd_pumped(stiff_req)->accepted);
    ASSERT_EQ(step_rt(400), controller_interface::return_type::OK);

    const double q0_saved = q_state_[0];
    q_state_[0] += 1.2;
    ASSERT_EQ(step_rt(1010), controller_interface::return_type::OK);
    CS st_sat;
    ASSERT_TRUE(wait_status(CS::MODE_ESTOP, st_sat));
    EXPECT_EQ(st_sat.estop_reason, CS::ESTOP_COMPLIANCE_SATURATION);
    q_state_[0] = q0_saved;
    clear_estop_stationary();
    // Allow bumpless NORMAL recovery bias (~50 Nm from prior saturation) to decay to 0 before TEACH.
    ASSERT_EQ(step_rt(350), controller_interface::return_type::OK);
  }

  // C) MODE_TEACH sensitivity damping & q_target == q, plus MODE_COMPLIANCE_STOPPING
  //    (clean deceleration to NORMAL AND 1.5 s stopping timeout E-STOP).
  {
    auto teach_req = std::make_shared<CmdSrv::Request>();
    teach_req->command = CmdSrv::Request::CMD_ENTER_TEACH;
    teach_req->compliance.sensitivity = 1.0;
    auto teach_resp = send_cmd_pumped(teach_req);
    ASSERT_TRUE(teach_resp && teach_resp->accepted);
    EXPECT_EQ(teach_resp->current_mode, CS::MODE_TEACH);
    ASSERT_EQ(step_rt(500), controller_interface::return_type::OK);

    // Shadow SHM tracks measured q in TEACH (q_target == q).
    const double q0_orig = q_state_[0];
    q_state_[0] = q0_orig + 0.2;
    ASSERT_EQ(step_rt(2), controller_interface::return_type::OK);
    lite6_interfaces::shm::ShmHandle<lite6_interfaces::shm::StateShmSegment> shm;
    ASSERT_TRUE(shm.open(false));
    lite6_interfaces::shm::ShadowStatePod spod{};
    uint64_t seq = 0;
    ASSERT_TRUE(shm->shadow_state.read(spod, seq));
    EXPECT_NEAR(spod.position[0], q_state_[0], 1e-12);

    // Compare damping magnitude at sensitivity 1 (heavier) vs sensitivity 5 (lighter).
    dq_state_[0] = 0.5;
    ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    const double tau_teach_s1 = tau_cmd_[0];  // gravity on joint1 is ~0

    auto teach_upd = std::make_shared<CmdSrv::Request>();
    teach_upd->command = CmdSrv::Request::CMD_UPDATE_COMPLIANCE_SETTINGS;
    teach_upd->compliance.sensitivity = 5.0;
    ASSERT_TRUE(send_cmd_pumped(teach_upd)->accepted);
    ASSERT_EQ(step_rt(900), controller_interface::return_type::OK);
    const double tau_teach_s5 = tau_cmd_[0];
    EXPECT_LT(tau_teach_s1, 0.0);
    EXPECT_LT(tau_teach_s5, 0.0);
    EXPECT_LT(std::abs(tau_teach_s5), std::abs(tau_teach_s1));

    // Exit compliance while moving (dq = 0.5 rad/s) -> enters MODE_COMPLIANCE_STOPPING!
    auto exit_req = std::make_shared<CmdSrv::Request>();
    exit_req->command = CmdSrv::Request::CMD_ENTER_NORMAL;
    auto exit_resp = send_cmd_pumped(exit_req);
    ASSERT_TRUE(exit_resp && exit_resp->accepted);
    EXPECT_EQ(exit_resp->current_mode, CS::MODE_COMPLIANCE_STOPPING);

    // Part 1: Decelerate measured velocity to rest -> transitions cleanly to MODE_NORMAL at measured pose.
    dq_state_[0] = 0.0;
    CS st_norm;
    ASSERT_TRUE(wait_status(CS::MODE_NORMAL, st_norm));
    EXPECT_EQ(st_norm.mode, CS::MODE_NORMAL);

    // Part 2: Re-enter TEACH, exit while moving, and keep moving past 1.5 s -> ESTOP_COMPLIANCE_STOPPING_TIMEOUT!
    teach_resp = send_cmd_pumped(teach_req);
    ASSERT_TRUE(teach_resp && teach_resp->accepted);
    dq_state_[0] = 0.5;
    exit_resp = send_cmd_pumped(exit_req);
    ASSERT_TRUE(exit_resp && exit_resp->accepted);
    EXPECT_EQ(exit_resp->current_mode, CS::MODE_COMPLIANCE_STOPPING);
    ASSERT_EQ(step_rt(1550), controller_interface::return_type::OK);
    CS st_stop_to;
    ASSERT_TRUE(wait_status(CS::MODE_ESTOP, st_stop_to));
    EXPECT_EQ(st_stop_to.estop_reason, CS::ESTOP_COMPLIANCE_STOPPING_TIMEOUT);

    q_state_[0] = q0_orig;
    clear_estop_stationary();
  }

  // D) Velocity E-STOP (> 3.0 rad/s) + CMD_CLEAR_ESTOP speed rejection + stationary clear.
  {
    auto enter_req = std::make_shared<CmdSrv::Request>();
    enter_req->command = CmdSrv::Request::CMD_ENTER_JOINT_IMPEDANCE;
    ASSERT_TRUE(send_cmd_pumped(enter_req)->accepted);
    dq_state_[3] = 3.5;
    ASSERT_EQ(step_rt(2), controller_interface::return_type::OK);
    CS st;
    ASSERT_TRUE(wait_status(CS::MODE_ESTOP, st));
    EXPECT_EQ(st.estop_reason, CS::ESTOP_COMPLIANCE_VELOCITY_LIMIT);
    EXPECT_EQ(st.estop_joint, 3);

    auto clear_req = std::make_shared<CmdSrv::Request>();
    clear_req->command = CmdSrv::Request::CMD_CLEAR_ESTOP;
    auto clear_fast = send_cmd_pumped(clear_req);
    ASSERT_NE(clear_fast, nullptr);
    EXPECT_FALSE(clear_fast->accepted);
    EXPECT_EQ(clear_fast->ack_result, CmdSrv::Response::ACK_REJECTED_SPEED);

    clear_estop_stationary();
  }

  // E) Reactivation safety invariant: stop executor cleanly before deactivate + reactivate;
  //    reactivated controller MUST start latched in MODE_ESTOP (ESTOP_EXTERNAL).
  stop_executor();
  ASSERT_EQ(ctrl_->get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(ctrl_->get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  start_executor();
  CS react_st;
  ASSERT_TRUE(wait_status(CS::MODE_ESTOP, react_st));
  EXPECT_EQ(react_st.estop_reason, CS::ESTOP_EXTERNAL);
}

// ---------------------------------------------------------------------------
// 4. Rigid FollowJointTrajectory Execution (Friction FF + Point Effort FF),
//    Goal Fuzzing, Cancel Braking, SpliceJointTrajectory Matrix, SYS_ID
//    Execution, Path-Position E-STOP & Epoch Guards
// ---------------------------------------------------------------------------
TEST_F(CtcHarnessFixture, RigidTrajectoryExecutionSpliceSysIdAndEpochGuards)
{
  auto make_valid_hold_goal = [&]() {
    FJT::Goal g;
    g.trajectory.joint_names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    for (int k = 0; k < 5; ++k) {
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.time_from_start = rclcpp::Duration::from_seconds(0.001 * k);
      pt.positions.assign(q_state_.begin(), q_state_.end());
      pt.velocities.assign(6, 0.0);
      pt.accelerations.assign(6, 0.0);
      g.trajectory.points.push_back(pt);
    }
    return g;
  };

  auto send_goal_expect_reject = [&](const FJT::Goal & goal) {
    auto fut = fjt_cli_->async_send_goal(goal);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      step_rt(1);
      if (fut.wait_for(std::chrono::milliseconds(1)) == std::future_status::ready) {
        EXPECT_EQ(fut.get(), nullptr);
        return;
      }
    }
    FAIL() << "Timed out waiting for goal rejection";
  };

  auto wait_goal_handle = [&](auto & fut) {
    // Goal admission and handle_accepted execute purely on the non-RT executor thread;
    // do not call step_rt() here so the trajectory starts deterministically at k == 0.
    if (fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready) {
      auto gh = fut.get();
      if (gh != nullptr) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }
      return gh;
    }
    return decltype(fut.get()){nullptr};
  };

  // A) Positive acceptance & completion of the unmutated hold goal (proving mutations below
  //    actually caused rejection rather than a broken base goal).
  {
    auto g = make_valid_hold_goal();
    auto gh_fut = fjt_cli_->async_send_goal(g);
    auto gh = wait_goal_handle(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fjt_cli_->async_get_result(gh);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(20);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  }

  // B) Invalid trajectory admission fuzzing + entry continuity guard (no E-STOP triggered).
  {
    auto g = make_valid_hold_goal();
    g.trajectory.header.stamp.sec = 123;
    send_goal_expect_reject(g);
  }
  {
    auto g = make_valid_hold_goal();
    g.trajectory.points[2].time_from_start = rclcpp::Duration::from_seconds(0.0025);
    send_goal_expect_reject(g);
  }
  {
    auto g = make_valid_hold_goal();
    g.trajectory.points.back().velocities[0] = 0.01;
    send_goal_expect_reject(g);
  }
  {
    auto g = make_valid_hold_goal();
    g.trajectory.points[2].positions[0] += 0.05;
    send_goal_expect_reject(g);
  }
  {
    auto g = make_valid_hold_goal();
    for (auto & pt : g.trajectory.points) {
      pt.positions[0] += 0.25;  // violates entry continuity (tol 0.05 rad)
    }
    send_goal_expect_reject(g);
  }

  // C) Moving 1 kHz FollowJointTrajectory with non-zero dq_ref and point effort FF:
  //    verify exact friction FF + point effort FF against independent Pinocchio RNEA!
  {
    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] += 0.20;
    const double ff_peak = 2.0;
    auto g = make_quintic_fjt(q0, q1, 0.40, ff_peak);
    auto gh_fut = fjt_cli_->async_send_goal(g);
    auto gh = wait_goal_handle(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fjt_cli_->async_get_result(gh);

    // Wait for RT to start the goal (first cycle), then track samples closely and audit mid-flight torque!
    bool checked_midflight = false;
    const size_t n_pts = g.trajectory.points.size();
    for (size_t k = 0; k < n_pts + 1050; ++k) {
      const size_t idx = std::min(k, n_pts - 1);
      const auto & pt = g.trajectory.points[idx];
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = pt.positions[j];
        dq_state_[j] = pt.velocities[j];
      }
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
      if (!checked_midflight && k == 200) {
        // At t = 0.20 s (midpoint u = 0.5), e == 0, de == 0, integral == 0 (since e == 0 throughout!).
        // Expected tau[0] = RNEA[0] + armature[0]*ddq[0] + fv[0]*dq[0] + fc[0]*tanh(300*dq[0]) + pt.effort[0].
        Eigen::Matrix<double, 8, 1> Q, V, A;
        Q << q_state_[0], q_state_[1], q_state_[2], q_state_[3], q_state_[4], q_state_[5], g_pos_[0], g_pos_[1];
        V << dq_state_[0], dq_state_[1], dq_state_[2], dq_state_[3], dq_state_[4], dq_state_[5], 0.0, 0.0;
        A << pt.accelerations[0], pt.accelerations[1], pt.accelerations[2],
             pt.accelerations[3], pt.accelerations[4], pt.accelerations[5], 0.0, 0.0;
        pinocchio::rnea(pin_model_, pin_data_, Q, V, A);
        const double tau_fric_0 = 1.0 * pt.velocities[0] + 1.5 * std::tanh(300.0 * pt.velocities[0]);
        const double expected_tau0 =
          pin_data_.tau[0] + 0.1 * pt.accelerations[0] + tau_fric_0 + pt.effort[0];
        EXPECT_NEAR(tau_cmd_[0], expected_tau0, 1e-5);
        checked_midflight = true;
      }
      if (k % 20 == 0 &&
          res_fut.wait_for(std::chrono::milliseconds(1)) == std::future_status::ready)
      {
        break;
      }
    }
    ASSERT_TRUE(checked_midflight);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(20);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::SUCCEEDED);
    // The finished-goal record names this goal and its original (unspliced) completion.
    CS finished;
    ASSERT_TRUE(wait_finished_record(gh->get_goal_id(), finished));
    EXPECT_FALSE(finished.finished_trajectory_on_splice_tail);
    EXPECT_EQ(finished.finished_trajectory_splice_switch_time, builtin_interfaces::msg::Duration{});
    EXPECT_FALSE(finished.rigid_trajectory_active);
  }

  // D) Mid-flight cancel braking -> ResultCode::CANCELED, controller stays in MODE_NORMAL.
  {
    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] -= 0.20;
    auto g = make_quintic_fjt(q0, q1, 0.60);
    auto gh_fut = fjt_cli_->async_send_goal(g);
    auto gh = wait_goal_handle(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fjt_cli_->async_get_result(gh);

    for (size_t k = 0; k < 150; ++k) {
      const auto & pt = g.trajectory.points[k];
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = pt.positions[j];
        dq_state_[j] = pt.velocities[j];
      }
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    }
    auto cancel_fut = fjt_cli_->async_cancel_goal(gh);
    // Simulate smooth braking to rest while pumping cancel completion.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      for (size_t j = 0; j < 6; ++j) {
        dq_state_[j] *= 0.85;
        if (std::abs(dq_state_[j]) < 1e-4) {
          dq_state_[j] = 0.0;
        }
      }
      step_rt(5);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::CANCELED);
    CS st_post;
    ASSERT_TRUE(wait_status(CS::MODE_NORMAL, st_post));
    EXPECT_EQ(st_post.mode, CS::MODE_NORMAL);
    CS finished;
    ASSERT_TRUE(wait_finished_record(gh->get_goal_id(), finished));
    EXPECT_FALSE(finished.finished_trajectory_on_splice_tail);
    dq_state_.fill(0.0);
  }

  // E) SpliceJointTrajectory full positive & negative matrix.
  {
    // No active parent -> RESULT_REJECTED_PARENT.
    auto empty_splice = std::make_shared<SpliceSrv::Request>();
    auto r_no_parent = send_splice_pumped(empty_splice);
    ASSERT_NE(r_no_parent, nullptr);
    EXPECT_FALSE(r_no_parent->adopted);
    EXPECT_EQ(r_no_parent->result_code, SpliceSrv::Response::RESULT_REJECTED_PARENT);

    // Start a 1.0 s parent trajectory along joint1.
    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] += 0.30;
    auto g = make_quintic_fjt(q0, q1, 1.00);
    auto gh_fut = fjt_cli_->async_send_goal(g);
    auto gh = wait_goal_handle(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fjt_cli_->async_get_result(gh);

    size_t parent_idx = 0;
    auto track_parent_step = [&]() {
      const size_t idx = std::min(parent_idx, g.trajectory.points.size() - 1);
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = g.trajectory.points[idx].positions[j];
        dq_state_[j] = g.trajectory.points[idx].velocities[j];
      }
      ++parent_idx;
      step_rt(1);
    };
    for (int k = 0; k < 100; ++k) {
      track_parent_step();
    }

    // Build a valid C^2 splice tail starting at switch_idx = 300 (t = 0.300 s) braking smoothly to rest.
    const size_t sw_idx = 300;
    const auto & sw_pt = g.trajectory.points[sw_idx];
    auto build_valid_splice_req = [&]() {
      auto req = std::make_shared<SpliceSrv::Request>();
      req->parent_goal_id = gh->get_goal_id();
      req->switch_time = sw_pt.time_from_start;
      req->trajectory.joint_names = g.trajectory.joint_names;
      // Cubic/quintic braking tail from (q_sw, v_sw, a_sw) to rest over T_tail = 0.40 s.
      const int tail_n = 400;
      const double T = tail_n * 0.001;
      for (int k = 0; k <= tail_n; ++k) {
        const double tau = k * 0.001;
        // Construct exact PVA on joint0 using 5th-order Hermite from (q_sw, v_sw, a_sw) to (q_end, 0, 0)
        // where q_end = q_sw + 0.5*v_sw*T + a_sw*T*T/12.
        const double q_s = sw_pt.positions[0];
        const double v_s = sw_pt.velocities[0];
        const double a_s = sw_pt.accelerations[0];
        const double q_e = q_s + 0.5 * v_s * T + (1.0 / 12.0) * a_s * T * T;
        const double d = q_e - q_s;
        const double c0 = q_s;
        const double c1 = v_s;
        const double c2 = 0.5 * a_s;
        const double c3 = (10.0 * d - 6.0 * v_s * T - 1.5 * a_s * T * T) / (T * T * T);
        const double c4 = (-15.0 * d + 8.0 * v_s * T + 1.5 * a_s * T * T) / (T * T * T * T);
        const double c5 = (6.0 * d - 3.0 * v_s * T - 0.5 * a_s * T * T) / (T * T * T * T * T);

        trajectory_msgs::msg::JointTrajectoryPoint pt;
        pt.time_from_start = rclcpp::Duration::from_seconds(0.300 + tau);
        pt.positions = sw_pt.positions;
        pt.velocities.assign(6, 0.0);
        pt.accelerations.assign(6, 0.0);
        if (k == 0) {
          pt.positions[0] = q_s;
          pt.velocities[0] = v_s;
          pt.accelerations[0] = a_s;
        } else if (k == tail_n) {
          pt.positions[0] = q_e;
          pt.velocities[0] = 0.0;
          pt.accelerations[0] = 0.0;
        } else {
          const double t2 = tau * tau;
          const double t3 = t2 * tau;
          const double t4 = t3 * tau;
          const double t5 = t4 * tau;
          pt.positions[0] = c0 + c1 * tau + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5;
          pt.velocities[0] = c1 + 2.0 * c2 * tau + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4;
          pt.accelerations[0] = 2.0 * c2 + 6.0 * c3 * tau + 12.0 * c4 * t2 + 20.0 * c5 * t3;
        }
        req->trajectory.points.push_back(std::move(pt));
      }
      return req;
    };

    // 1) Wrong epoch -> RESULT_REJECTED_EPOCH.
    {
      auto req = build_valid_splice_req();
      req->expected_controller_epoch = 999999ULL;
      auto r = send_splice_pumped(req, track_parent_step);
      ASSERT_NE(r, nullptr);
      EXPECT_FALSE(r->adopted);
      EXPECT_EQ(r->result_code, SpliceSrv::Response::RESULT_REJECTED_EPOCH);
    }
    // 2) Wrong parent goal ID -> RESULT_REJECTED_PARENT.
    {
      auto req = build_valid_splice_req();
      req->parent_goal_id[0] ^= 0xFF;
      auto r = send_splice_pumped(req, track_parent_step);
      ASSERT_NE(r, nullptr);
      EXPECT_FALSE(r->adopted);
      EXPECT_EQ(r->result_code, SpliceSrv::Response::RESULT_REJECTED_PARENT);
    }
    // 3) Discontinuity > 1e-9 at switch_time -> RESULT_REJECTED_INVALID_ARG.
    {
      auto req = build_valid_splice_req();
      req->trajectory.points[0].positions[0] += 1e-6;
      auto r = send_splice_pumped(req, track_parent_step);
      ASSERT_NE(r, nullptr);
      EXPECT_FALSE(r->adopted);
      EXPECT_EQ(r->result_code, SpliceSrv::Response::RESULT_REJECTED_INVALID_ARG);
    }
    // 4) Switch time already passed (PVA-valid tail at t=0.05 s < elapsed ~0.10 s) -> RESULT_REJECTED_TIMING.
    {
      const auto & past_pt = g.trajectory.points[50];
      auto req = std::make_shared<SpliceSrv::Request>();
      req->parent_goal_id = gh->get_goal_id();
      req->switch_time = past_pt.time_from_start;
      req->trajectory.joint_names = g.trajectory.joint_names;
      const int tail_n = 400;
      const double T = tail_n * 0.001;
      const double q_s = past_pt.positions[0];
      const double v_s = past_pt.velocities[0];
      const double a_s = past_pt.accelerations[0];
      const double q_e = q_s + 0.5 * v_s * T + (1.0 / 12.0) * a_s * T * T;
      const double d = q_e - q_s;
      const double c0 = q_s;
      const double c1 = v_s;
      const double c2 = 0.5 * a_s;
      const double c3 = (10.0 * d - 6.0 * v_s * T - 1.5 * a_s * T * T) / (T * T * T);
      const double c4 = (-15.0 * d + 8.0 * v_s * T + 1.5 * a_s * T * T) / (T * T * T * T);
      const double c5 = (6.0 * d - 3.0 * v_s * T - 0.5 * a_s * T * T) / (T * T * T * T * T);
      for (int k = 0; k <= tail_n; ++k) {
        const double tau = k * 0.001;
        const double t2 = tau * tau, t3 = t2 * tau, t4 = t3 * tau, t5 = t4 * tau;
        trajectory_msgs::msg::JointTrajectoryPoint pt = past_pt;
        pt.time_from_start = rclcpp::Duration::from_seconds(0.050 + tau);
        pt.positions[0] = c0 + c1 * tau + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5;
        pt.velocities[0] = (k == tail_n) ? 0.0 : (c1 + 2.0 * c2 * tau + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4);
        pt.accelerations[0] = (k == tail_n) ? 0.0 : (2.0 * c2 + 6.0 * c3 * tau + 12.0 * c4 * t2 + 20.0 * c5 * t3);
        req->trajectory.points.push_back(std::move(pt));
      }
      auto r = send_splice_pumped(req, track_parent_step);
      ASSERT_NE(r, nullptr);
      EXPECT_FALSE(r->adopted);
      EXPECT_EQ(r->result_code, SpliceSrv::Response::RESULT_REJECTED_TIMING);
    }
    // 5) Valid seamless splice -> RESULT_ADOPTED and parent goal settles at spliced endpoint!
    auto valid_req = build_valid_splice_req();
    const double spliced_final_q0 = valid_req->trajectory.points.back().positions[0];
    ASSERT_LT(spliced_final_q0, q1[0] - 0.05);  // meaningfully shorter than original target
    auto splice_resp = send_splice_pumped(valid_req, track_parent_step);
    ASSERT_NE(splice_resp, nullptr);
    EXPECT_TRUE(splice_resp->adopted) << splice_resp->message;
    EXPECT_EQ(splice_resp->result_code, SpliceSrv::Response::RESULT_ADOPTED);

    // Track remainder of parent up to sw_idx, then track the adopted splice tail to completion.
    while (parent_idx < sw_idx) {
      track_parent_step();
    }
    for (size_t k = 0; k < valid_req->trajectory.points.size(); ++k) {
      const auto & pt = valid_req->trajectory.points[k];
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = pt.positions[j];
        dq_state_[j] = pt.velocities[j];
      }
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(20);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_NEAR(q_state_[0], spliced_final_q0, 1e-9);
    // SUCCEEDED alone cannot tell a tail stop from completion; the correlated record can.
    CS finished;
    ASSERT_TRUE(wait_finished_record(gh->get_goal_id(), finished));
    EXPECT_TRUE(finished.finished_trajectory_on_splice_tail);
    EXPECT_EQ(finished.finished_trajectory_splice_switch_time, valid_req->switch_time);
  }

  // E2) Closed-loop parent (out and back to its start pose) with an early adopted splice whose
  //     reply is dropped unread: the tail stops within 0.01 rad of the parent's FINAL pose even
  //     though almost the whole block remains, so the stopped pose cannot reveal the outcome.
  //     The finished-goal record still reports the adopted tail and its switch time.
  {
    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] += 0.25;
    auto g = make_quintic_fjt(q0, q1, 1.0);
    const auto back = make_quintic_fjt(q1, q0, 1.0);
    for (size_t k = 1; k < back.trajectory.points.size(); ++k) {
      auto pt = back.trajectory.points[k];
      pt.time_from_start = rclcpp::Duration::from_seconds(1.0 + 0.001 * static_cast<double>(k));
      g.trajectory.points.push_back(std::move(pt));
    }
    auto gh_fut = fjt_cli_->async_send_goal(g);
    auto gh = wait_goal_handle(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fjt_cli_->async_get_result(gh);

    size_t parent_idx = 0;
    auto track_parent_step = [&]() {
      const size_t idx = std::min(parent_idx, g.trajectory.points.size() - 1);
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = g.trajectory.points[idx].positions[j];
        dq_state_[j] = g.trajectory.points[idx].velocities[j];
      }
      ++parent_idx;
      step_rt(1);
    };
    for (int k = 0; k < 20; ++k) {
      track_parent_step();
    }

    // Quintic braking tail from the parent sample at 0.100 s to rest over 0.100 s.
    const size_t sw_idx = 100;
    const auto & sw_pt = g.trajectory.points[sw_idx];
    auto req = std::make_shared<SpliceSrv::Request>();
    req->parent_goal_id = gh->get_goal_id();
    req->switch_time = sw_pt.time_from_start;
    req->trajectory.joint_names = g.trajectory.joint_names;
    {
      const int tail_n = 100;
      const double T = tail_n * 0.001;
      const double q_s = sw_pt.positions[0];
      const double v_s = sw_pt.velocities[0];
      const double a_s = sw_pt.accelerations[0];
      const double d = 0.5 * v_s * T + (1.0 / 12.0) * a_s * T * T;
      const double c3 = (10.0 * d - 6.0 * v_s * T - 1.5 * a_s * T * T) / (T * T * T);
      const double c4 = (-15.0 * d + 8.0 * v_s * T + 1.5 * a_s * T * T) / (T * T * T * T);
      const double c5 = (6.0 * d - 3.0 * v_s * T - 0.5 * a_s * T * T) / (T * T * T * T * T);
      for (int k = 0; k <= tail_n; ++k) {
        const double tau = k * 0.001;
        const double t2 = tau * tau, t3 = t2 * tau, t4 = t3 * tau, t5 = t4 * tau;
        trajectory_msgs::msg::JointTrajectoryPoint pt = sw_pt;
        pt.time_from_start = rclcpp::Duration::from_seconds(0.100 + tau);
        if (k == tail_n) {
          pt.positions[0] = q_s + d;
          pt.velocities[0] = 0.0;
          pt.accelerations[0] = 0.0;
        } else if (k > 0) {
          pt.positions[0] = q_s + v_s * tau + 0.5 * a_s * t2 + c3 * t3 + c4 * t4 + c5 * t5;
          pt.velocities[0] = v_s + a_s * tau + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4;
          pt.accelerations[0] = a_s + 6.0 * c3 * tau + 12.0 * c4 * t2 + 20.0 * c5 * t3;
        }
        req->trajectory.points.push_back(std::move(pt));
      }
    }
    // Missing reply: submit, then discard the pending response before it can arrive.
    auto splice_fut = splice_cli_->async_send_request(req);
    splice_cli_->remove_pending_request(splice_fut);
    while (parent_idx < sw_idx) {
      track_parent_step();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));  // let the service register it
    }
    for (size_t k = 0; k < req->trajectory.points.size(); ++k) {
      const auto & pt = req->trajectory.points[k];
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = pt.positions[j];
        dq_state_[j] = pt.velocities[j];
      }
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(20);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::SUCCEEDED);
    const auto & parent_final = g.trajectory.points.back().positions;
    double end_err = 0.0;
    for (size_t j = 0; j < 6; ++j) {
      end_err = std::max(end_err, std::abs(q_state_[j] - parent_final[j]));
    }
    EXPECT_LT(end_err, 0.01);  // indistinguishable from completion by pose
    EXPECT_NEAR(q_state_[0], req->trajectory.points.back().positions[0], 1e-9);
    CS finished;
    ASSERT_TRUE(wait_finished_record(gh->get_goal_id(), finished));
    EXPECT_TRUE(finished.finished_trajectory_on_splice_tail);
    EXPECT_EQ(finished.finished_trajectory_splice_switch_time, req->switch_time);
    dq_state_.fill(0.0);
  }

  // F) SYS_ID trajectory execution: verify tau_fric_ == 0 & integral_effort_ == 0!
  {
    auto enter_sysid = std::make_shared<CmdSrv::Request>();
    enter_sysid->command = CmdSrv::Request::CMD_ENTER_SYSID;
    ASSERT_TRUE(send_cmd_pumped(enter_sysid)->accepted);

    // Splice while in MODE_SYSID must be rejected with RESULT_REJECTED_STATE.
    auto bad_splice = std::make_shared<SpliceSrv::Request>();
    auto r_sp = send_splice_pumped(bad_splice);
    ASSERT_NE(r_sp, nullptr);
    EXPECT_EQ(r_sp->result_code, SpliceSrv::Response::RESULT_REJECTED_STATE);

    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] += 0.15;
    auto g = make_quintic_fjt(q0, q1, 0.60);
    auto gh_fut = fjt_cli_->async_send_goal(g);
    auto gh = wait_goal_handle(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fjt_cli_->async_get_result(gh);

    bool checked_no_fric = false;
    for (size_t k = 0; k < g.trajectory.points.size(); ++k) {
      const auto & pt = g.trajectory.points[k];
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = pt.positions[j];
        dq_state_[j] = pt.velocities[j];
      }
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
      if (!checked_no_fric && k == 300) {
        Eigen::Matrix<double, 8, 1> Q, V, A;
        Q << q_state_[0], q_state_[1], q_state_[2], q_state_[3], q_state_[4], q_state_[5], g_pos_[0], g_pos_[1];
        V << dq_state_[0], dq_state_[1], dq_state_[2], dq_state_[3], dq_state_[4], dq_state_[5], 0.0, 0.0;
        A << pt.accelerations[0], pt.accelerations[1], pt.accelerations[2],
             pt.accelerations[3], pt.accelerations[4], pt.accelerations[5], 0.0, 0.0;
        pinocchio::rnea(pin_model_, pin_data_, Q, V, A);
        // NO friction FF and NO integral in SYS_ID!
        EXPECT_NEAR(tau_cmd_[0], pin_data_.tau[0] + 0.1 * pt.accelerations[0], 1e-6);
        checked_no_fric = true;
      }
    }
    ASSERT_TRUE(checked_no_fric);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(20);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::SUCCEEDED);

    auto exit_sysid = std::make_shared<CmdSrv::Request>();
    exit_sysid->command = CmdSrv::Request::CMD_ENTER_NORMAL;
    ASSERT_TRUE(send_cmd_pumped(exit_sysid)->accepted);
  }

  // G) Path-position tracking fault during rigid execution triggers ESTOP_TRAJECTORY_PATH_POSITION.
  //    Choose peak velocity (0.375 rad/s) strictly below path_velocity_tolerance (0.5 rad/s) so
  //    position tracking error (> 0.10 rad) trips deterministically before velocity tolerance!
  {
    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] += 0.20;
    auto g = make_quintic_fjt(q0, q1, 1.00);
    auto gh_fut = fjt_cli_->async_send_goal(g);
    auto gh = wait_goal_handle(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fjt_cli_->async_get_result(gh);

    // Hold measured q_state_ frozen at q0 while trajectory moves 0.40 rad -> exceeds path tolerance!
    CS st_fault;
    ASSERT_TRUE(wait_status(CS::MODE_ESTOP, st_fault));
    EXPECT_EQ(st_fault.estop_reason, CS::ESTOP_TRAJECTORY_PATH_POSITION);
    EXPECT_EQ(st_fault.estop_joint, 0);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(10);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::ABORTED);
    clear_estop_stationary();
  }

  // H) Epoch guards: matching expected_epoch succeeds, wrong epoch returns ACK_REJECTED_EPOCH,
  //    and CMD_ESTOP bypasses expected_epoch unconditionally.
  {
    CS st_cur;
    ASSERT_TRUE(wait_status(CS::MODE_NORMAL, st_cur));
    ASSERT_GT(st_cur.controller_epoch, 0ULL);

    auto ok_req = std::make_shared<CmdSrv::Request>();
    ok_req->command = CmdSrv::Request::CMD_ENTER_TEACH;
    ok_req->expected_epoch = st_cur.controller_epoch;
    auto ok_resp = send_cmd_pumped(ok_req);
    ASSERT_TRUE(ok_resp && ok_resp->accepted);
    EXPECT_EQ(ok_resp->current_mode, CS::MODE_TEACH);

    auto exit_req = std::make_shared<CmdSrv::Request>();
    exit_req->command = CmdSrv::Request::CMD_ENTER_NORMAL;
    ASSERT_TRUE(send_cmd_pumped(exit_req)->accepted);

    auto bad_req = std::make_shared<CmdSrv::Request>();
    bad_req->command = CmdSrv::Request::CMD_ENTER_TEACH;
    bad_req->expected_epoch = st_cur.controller_epoch + 12345ULL;
    auto bad_resp = send_cmd_pumped(bad_req);
    ASSERT_NE(bad_resp, nullptr);
    EXPECT_FALSE(bad_resp->accepted);
    EXPECT_EQ(bad_resp->ack_result, CmdSrv::Response::ACK_REJECTED_EPOCH);

    auto estop_req = std::make_shared<CmdSrv::Request>();
    estop_req->command = CmdSrv::Request::CMD_ESTOP;
    estop_req->expected_epoch = 999999999ULL;
    auto estop_resp = send_cmd_pumped(estop_req);
    ASSERT_TRUE(estop_resp && estop_resp->accepted);
    EXPECT_EQ(estop_resp->current_mode, CS::MODE_ESTOP);
  }
}

// ---------------------------------------------------------------------------
// 5. FollowImpedanceTrajectory Action: Validation, END_TRANSITION_NORMAL
//    with Wrench FF, END_HOLD_CARTESIAN_IMPEDANCE, Cancellation, Epoch & Faults
// ---------------------------------------------------------------------------
TEST_F(CtcHarnessFixture, ImpedanceTrajectoryExecutionCancelEpochAndFaults)
{
  auto wait_fit_gh = [&](auto & fut) {
    if (fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready) {
      auto gh = fut.get();
      if (gh != nullptr) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }
      return gh;
    }
    ADD_FAILURE() << "Timed out waiting for impedance goal response";
    return decltype(fut.get()){nullptr};
  };

  // A) Invalid impedance goals must be rejected at goal callback.
  {
    auto bad_ns = make_quintic_fit(q_state_, q_state_, 0.10, FIT::Goal::END_TRANSITION_NORMAL);
    bad_ns.points[0].nullspace_stiffness = 1.0;  // unsupported non-zero nullspace stiffness
    auto fut = fit_cli_->async_send_goal(bad_ns);
    EXPECT_EQ(wait_fit_gh(fut), nullptr);

    auto bad_end = make_quintic_fit(q_state_, q_state_, 0.10, 99);
    auto fut2 = fit_cli_->async_send_goal(bad_end);
    EXPECT_EQ(wait_fit_gh(fut2), nullptr);
  }

  // B) Positive END_TRANSITION_NORMAL with non-zero wrench_ff:
  //    verify J^T * wrench_ff torque contribution & smooth transition back to MODE_NORMAL.
  {
    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] += 0.10;
    const std::array<double, 6> wrench_ff = {0.0, 0.0, -5.0, 0.0, 0.0, 0.0};
    auto g = make_quintic_fit(q0, q1, 0.50, FIT::Goal::END_TRANSITION_NORMAL, wrench_ff);
    auto gh_fut = fit_cli_->async_send_goal(g);
    auto gh = wait_fit_gh(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fit_cli_->async_get_result(gh);

    for (size_t k = 0; k < g.points.size(); ++k) {
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = g.points[k].positions[j];
        dq_state_[j] = g.points[k].velocities[j];
      }
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(15);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    const auto wrapped = res_fut.get();
    EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_EQ(wrapped.result->error_code, FIT::Result::SUCCESSFUL);

    CS st_end;
    ASSERT_TRUE(wait_status(CS::MODE_NORMAL, st_end));
    EXPECT_EQ(st_end.mode, CS::MODE_NORMAL);
  }

  // Matched stationary trials remove dynamics/friction confounders. In LWA convention,
  // tau(+w) - tau(0) must equal J^T w on every joint (also for opposite signs).
  Eigen::Matrix<double, 8, 1> Q;
  Q << q_state_[0], q_state_[1], q_state_[2], q_state_[3], q_state_[4], q_state_[5], g_pos_[0], g_pos_[1];
  Eigen::Matrix<double, 6, 8> jac;
  jac.setZero();
  pinocchio::computeFrameJacobian(pin_model_, pin_data_, Q,
    pin_model_.getFrameId("link_eef"), pinocchio::LOCAL_WORLD_ALIGNED, jac);
  auto stationary_wrench_trial = [&](const std::array<double, 6> & wrench) {
    auto goal = make_quintic_fit(q_state_, q_state_, 0.50,
      FIT::Goal::END_TRANSITION_NORMAL, wrench);
    auto future = fit_cli_->async_send_goal(goal);
    auto handle = wait_fit_gh(future);
    EXPECT_NE(handle, nullptr);
    if (!handle) { return std::array<double, 6>{}; }
    auto result = fit_cli_->async_get_result(handle);
    step_rt(350);
    const auto torque = tau_cmd_;
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready &&
           std::chrono::steady_clock::now() < end) { step_rt(10); }
    EXPECT_EQ(result.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    if (result.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
      EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
    }
    step_rt(400);  // Let transition bias decay before the next matched trial.
    return torque;
  };
  const auto baseline = stationary_wrench_trial({});
  for (int axis = 0; axis < 6; ++axis) {
    for (double sign : {-1.0, 1.0}) {
      std::array<double, 6> wrench{};
      wrench[axis] = sign * (axis < 3 ? 2.0 : 0.3);
      const auto torque = stationary_wrench_trial(wrench);
      for (int joint = 0; joint < 6; ++joint) {
        EXPECT_NEAR(torque[joint] - baseline[joint], jac(axis, joint) * wrench[axis], 1e-5)
          << "wrench axis=" << axis << " sign=" << sign << " joint=" << joint;
      }
    }
  }

  // C) Positive END_HOLD_CARTESIAN_IMPEDANCE -> completes SUCCEEDED and holds CARTESIAN_IMPEDANCE!
  {
    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] -= 0.10;
    auto g = make_quintic_fit(q0, q1, 0.50, FIT::Goal::END_HOLD_CARTESIAN_IMPEDANCE);
    auto gh_fut = fit_cli_->async_send_goal(g);
    auto gh = wait_fit_gh(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fit_cli_->async_get_result(gh);

    for (size_t k = 0; k < g.points.size(); ++k) {
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = g.points[k].positions[j];
        dq_state_[j] = g.points[k].velocities[j];
      }
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(15);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::SUCCEEDED);

    CS st_hold;
    ASSERT_TRUE(wait_status(CS::MODE_CARTESIAN_IMPEDANCE, st_hold));
    EXPECT_EQ(st_hold.mode, CS::MODE_CARTESIAN_IMPEDANCE);

    auto exit_req = std::make_shared<CmdSrv::Request>();
    exit_req->command = CmdSrv::Request::CMD_ENTER_NORMAL;
    ASSERT_TRUE(send_cmd_pumped(exit_req)->accepted);
  }

  // D) Mid-flight cancellation -> COMPLIANCE_STOPPING -> MODE_NORMAL & ResultCode::CANCELED.
  {
    const std::array<double, 6> q0 = q_state_;
    std::array<double, 6> q1 = q0;
    q1[0] += 0.20;
    auto g = make_quintic_fit(q0, q1, 0.70, FIT::Goal::END_TRANSITION_NORMAL);
    auto gh_fut = fit_cli_->async_send_goal(g);
    auto gh = wait_fit_gh(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fit_cli_->async_get_result(gh);

    for (size_t k = 0; k < 120; ++k) {
      for (size_t j = 0; j < 6; ++j) {
        q_state_[j] = g.points[k].positions[j];
        dq_state_[j] = g.points[k].velocities[j];
      }
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK);
    }
    (void)fit_cli_->async_cancel_goal(gh);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      for (size_t j = 0; j < 6; ++j) {
        dq_state_[j] *= 0.85;
        if (std::abs(dq_state_[j]) < 1e-4) {
          dq_state_[j] = 0.0;
        }
      }
      step_rt(5);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::CANCELED);
    dq_state_.fill(0.0);
    CS st_norm;
    ASSERT_TRUE(wait_status(CS::MODE_NORMAL, st_norm));
  }

  // E) Epoch mismatch on FollowImpedanceTrajectory -> aborted with CONTROLLER_EPOCH_MISMATCH.
  {
    auto g = make_quintic_fit(
      q_state_, q_state_, 0.10, FIT::Goal::END_TRANSITION_NORMAL,
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 987654321ULL);
    auto gh_fut = fit_cli_->async_send_goal(g);
    auto gh = wait_fit_gh(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fit_cli_->async_get_result(gh);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(10);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    const auto wrapped = res_fut.get();
    EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(wrapped.result->error_code, FIT::Result::CONTROLLER_EPOCH_MISMATCH);
  }

  // F) Joint deviation violation during impedance trajectory -> DEVIATION_LIMIT_VIOLATED + E-STOP.
  {
    const std::array<double, 6> q0 = q_state_;
    auto g = make_quintic_fit(q0, q0, 0.30, FIT::Goal::END_TRANSITION_NORMAL);
    auto gh_fut = fit_cli_->async_send_goal(g);
    auto gh = wait_fit_gh(gh_fut);
    ASSERT_NE(gh, nullptr);
    auto res_fut = fit_cli_->async_get_result(gh);

    ASSERT_EQ(step_rt(20), controller_interface::return_type::OK);
    q_state_[0] += 0.95;  // > imp_max_joint_deviation_ (0.80 rad)
    ASSERT_EQ(step_rt(5), controller_interface::return_type::OK);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline &&
           res_fut.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      step_rt(10);
    }
    ASSERT_EQ(res_fut.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
    const auto wrapped = res_fut.get();
    EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(wrapped.result->error_code, FIT::Result::DEVIATION_LIMIT_VIOLATED);

    CS st_dev;
    ASSERT_TRUE(wait_status(CS::MODE_ESTOP, st_dev));
    EXPECT_EQ(st_dev.estop_reason, CS::ESTOP_IMPEDANCE_TRAJECTORY_DEVIATION);
    q_state_ = q0;
    clear_estop_stationary();
  }
}

// ---------------------------------------------------------------------------
// 6. Real-Time Zero-Allocation Audit Across All Active Modes, NaN Hardware
//    State Fault (ESTOP_INVALID_STATE) & Invalid Configuration Rejection
// ---------------------------------------------------------------------------
TEST_F(CtcHarnessFixture, RtZeroAllocationAuditInvalidStateAndBadConfig)
{
  size_t detected = 0;
  {
    ScopedRtAllocAudit audit;
    void * (*volatile allocate)(size_t) = &std::malloc;
    void * (*volatile allocate_zero)(size_t, size_t) = &std::calloc;
    void * (*volatile resize)(void *, size_t) = &std::realloc;
    void * a = allocate(32);
    void * b = allocate_zero(2, 32);
    a = resize(a, 128);
    void * c = nullptr;
    const int aligned_result = ::posix_memalign(&c, 64, 128);
    Eigen::VectorXd eigen_alloc(127);
    eigen_alloc.setOnes();
    volatile double observed = eigen_alloc.sum();
    (void)observed;
    std::free(a); std::free(b); std::free(c);
    detected = audit.count();
    if (aligned_result != 0) { detected = 0; }
  }
  ASSERT_GE(detected, 5u) << "Allocation auditor failed its C/Eigen positive control";

  // A) Verify zero dynamic heap allocations inside update() across all steady control modes.
  auto audit_mode_rt_allocs = [&](const char * label) {
    // Warm up one publish cycle before enabling strict allocation counter.
    ASSERT_EQ(step_rt(25), controller_interface::return_type::OK) << label;
    for (int k = 0; k < 50; ++k) {
      ASSERT_EQ(step_rt_audited(), controller_interface::return_type::OK) << label;
    }
  };

  audit_mode_rt_allocs("MODE_NORMAL");

  auto req = std::make_shared<CmdSrv::Request>();
  req->command = CmdSrv::Request::CMD_ENTER_JOINT_IMPEDANCE;
  ASSERT_TRUE(send_cmd_pumped(req)->accepted);
  audit_mode_rt_allocs("MODE_JOINT_IMPEDANCE");

  req->command = CmdSrv::Request::CMD_ENTER_CARTESIAN_IMPEDANCE;
  ASSERT_TRUE(send_cmd_pumped(req)->accepted);
  audit_mode_rt_allocs("MODE_CARTESIAN_IMPEDANCE");

  req->command = CmdSrv::Request::CMD_ENTER_TEACH;
  ASSERT_TRUE(send_cmd_pumped(req)->accepted);
  audit_mode_rt_allocs("MODE_TEACH");

  req->command = CmdSrv::Request::CMD_ENTER_NORMAL;
  ASSERT_TRUE(send_cmd_pumped(req)->accepted);
  req->command = CmdSrv::Request::CMD_ENTER_SYSID;
  ASSERT_TRUE(send_cmd_pumped(req)->accepted);
  audit_mode_rt_allocs("MODE_SYSID");

  req->command = CmdSrv::Request::CMD_ESTOP;
  ASSERT_TRUE(send_cmd_pumped(req)->accepted);
  audit_mode_rt_allocs("MODE_ESTOP");
  clear_estop_stationary();

  req->command = CmdSrv::Request::CMD_ENTER_TEACH;
  ASSERT_TRUE(send_cmd_pumped(req)->accepted);
  dq_state_[0] = 0.2;
  req->command = CmdSrv::Request::CMD_ENTER_NORMAL;
  auto stopping = send_cmd_pumped(req);
  ASSERT_TRUE(stopping && stopping->current_mode == CS::MODE_COMPLIANCE_STOPPING);
  audit_mode_rt_allocs("MODE_COMPLIANCE_STOPPING");
  dq_state_.fill(0.0);
  step_rt(350);

  // B) NaN hardware feedback must fail update() with return_type::ERROR and zero commands.
  const double q2_saved = q_state_[2];
  q_state_[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(step_rt(1), controller_interface::return_type::ERROR);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(tau_cmd_[i], 0.0);
  }
  q_state_[2] = q2_saved;
  CS st_invalid;
  ASSERT_TRUE(wait_status(CS::MODE_ESTOP, st_invalid));
  EXPECT_EQ(st_invalid.estop_reason, CS::ESTOP_INVALID_STATE);
  EXPECT_EQ(st_invalid.estop_joint, 2);

  // C) Invalid on_configure parameter rejection on an independent controller instance.
  {
    auto bad_ctrl = std::make_unique<Lite6CTCController>();
    controller_interface::ControllerInterfaceParams p;
    p.controller_name = "ctc_bad_cfg_test";
    p.update_rate = 1000;
    p.controller_manager_update_rate = 1000;
    ASSERT_EQ(bad_ctrl->init(p), controller_interface::return_type::OK);
    // Negative kp violates strict positivity check in on_configure().
    (void)bad_ctrl->get_node()->set_parameters({
      rclcpp::Parameter("kp", std::vector<double>{-100, 3000, 3000, 3000, 3000, 3000}),
    });
    EXPECT_NE(
      bad_ctrl->configure().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  const unsigned long pid = static_cast<unsigned long>(::getpid());
  // Keep ROS_DOMAIN_ID strictly within the safe Linux non-ephemeral range [0, 101].
  const std::string domain_id = std::to_string(70UL + (pid % 15UL));
  const std::string shm_ns = "ut_ctc_" + std::to_string(pid);
  ::setenv("ROS_DOMAIN_ID", domain_id.c_str(), 1);
  ::setenv("LITE6_SHM_NAMESPACE", shm_ns.c_str(), 1);
  lite6_shm_unlink_region("state");

  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  lite6_shm_unlink_region("state");
  return rc;
}

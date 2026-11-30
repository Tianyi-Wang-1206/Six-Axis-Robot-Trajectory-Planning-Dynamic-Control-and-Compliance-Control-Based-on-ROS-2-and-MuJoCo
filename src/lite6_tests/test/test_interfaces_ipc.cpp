#include <gtest/gtest.h>

#include "lite6_hardware/simulation_exchange.hpp"
#include "lite6_interfaces/compliance_validation.hpp"
#include "lite6_interfaces/motion_contract.hpp"
#include "lite6_interfaces/msg/controller_status.hpp"
#include "lite6_interfaces/shm_registers.hpp"
#include "lite6_interfaces/srv/controller_command.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

extern "C" {
int64_t lite6_shm_steady_now_ns(void);
int lite6_shm_is_stamp_fresh(int64_t stamp_ns, int64_t now_ns, int64_t max_age_ns);
size_t lite6_shm_joint_pod_size(void);
size_t lite6_shm_sysid_pod_size(void);
void * lite6_shm_state_open_ex(int writable, int * out_status);
void * lite6_shm_state_open(int writable);
void lite6_shm_state_close(void * handle);
int lite6_shm_read_joint_state(
  void * handle,
  lite6_interfaces::shm::JointStatePod * out,
  uint64_t * out_seq);
void * lite6_shm_sysid_open_ex(int writable, int * out_status);
void * lite6_shm_sysid_open(int writable);
void lite6_shm_sysid_close(void * handle);
void lite6_shm_sysid_set_active(void * handle, int active, int64_t heartbeat_ns);
void lite6_shm_sysid_discard_all(void * handle);
size_t lite6_shm_sysid_pop_batch(
  void * handle,
  lite6_interfaces::shm::SysIdSamplePod * out,
  size_t max_count);
uint64_t lite6_shm_sysid_dropped(void * handle);
int lite6_shm_unlink_region(const char * suffix);
}

namespace
{

using namespace lite6_interfaces;
using namespace lite6_interfaces::shm;
using lite6_hardware::detail::LatestSnapshot;
using lite6_hardware::detail::SpscQueue;

struct TestStampItem
{
  int64_t issued_ns = 0;
  uint64_t payload = 0;
};

struct alignas(8) MultiWordPod
{
  uint64_t words[8]{};
};

class ScopedShmNamespace
{
public:
  explicit ScopedShmNamespace(std::string ns)
  : ns_(std::move(ns))
  {
    const char * prev = std::getenv("LITE6_SHM_NAMESPACE");
    if (prev) {
      had_prev_ = true;
      prev_ = prev;
    }
    ::setenv("LITE6_SHM_NAMESPACE", ns_.c_str(), 1);
    cleanup_regions();
  }

  ~ScopedShmNamespace()
  {
    cleanup_regions();
    if (had_prev_) {
      ::setenv("LITE6_SHM_NAMESPACE", prev_.c_str(), 1);
    } else {
      ::unsetenv("LITE6_SHM_NAMESPACE");
    }
  }

  static void cleanup_regions()
  {
    lite6_shm_unlink_region("state");
    lite6_shm_unlink_region("perturb");
    lite6_shm_unlink_region("sysid");
  }

private:
  std::string ns_;
  bool had_prev_ = false;
  std::string prev_;
};

std::string build_expected_region_name(const std::string & sanitized_ns, const char * suffix)
{
  return "/lite6_shm_" + sanitized_ns + "_" + std::string(suffix) + "_v" +
         std::to_string(kShmVersion) + "_" +
         std::to_string(static_cast<unsigned long>(::geteuid()));
}

// ---------------------------------------------------------------------------
// 1. Contract Hierarchy, Cross-Message Constant Parity & Exact POD ABI
// ---------------------------------------------------------------------------
TEST(InterfacesIpcTest, MotionContractHierarchyAndPodAbi)
{
  EXPECT_DOUBLE_EQ(contract::kControlRateHz * contract::kControlDtSec, 1.0);
  EXPECT_LT(contract::kPlannerSettleSpeedRadPerSec, contract::kRigidGoalVelocityToleranceRadPerSec);
  EXPECT_LT(contract::kRigidGoalVelocityToleranceRadPerSec, contract::kControllerEntryMaxSpeedRadPerSec);
  EXPECT_LE(contract::kControllerEntryMaxSpeedRadPerSec, contract::kClearEstopMaxSpeedRadPerSec);

  // Sec/ns timeout consistency rather than magic-number duplication.
  EXPECT_EQ(
    contract::kControllerStatusStaleTimeoutNs,
    static_cast<int64_t>(std::llround(contract::kControllerStatusStaleTimeoutSec * 1e9)));
  EXPECT_EQ(
    contract::kJointStateStaleTimeoutNs,
    static_cast<int64_t>(std::llround(contract::kJointStateStaleTimeoutSec * 1e9)));
  EXPECT_GE(contract::kDefaultImpedanceTransitionTimeSec, contract::kMinTransitionTimeSec);
  EXPECT_LE(contract::kDefaultImpedanceTransitionTimeSec, contract::kMaxTransitionTimeSec);

  // Exact ROS message/service ACK constant parity.
  using CS = msg::ControllerStatus;
  using Resp = srv::ControllerCommand::Response;
  EXPECT_EQ(CS::ACK_NONE, Resp::ACK_NONE);
  EXPECT_EQ(CS::ACK_APPLIED, Resp::ACK_APPLIED);
  EXPECT_EQ(CS::ACK_REJECTED_STATE, Resp::ACK_REJECTED_STATE);
  EXPECT_EQ(CS::ACK_REJECTED_SPEED, Resp::ACK_REJECTED_SPEED);
  EXPECT_EQ(CS::ACK_REJECTED_LIMIT, Resp::ACK_REJECTED_LIMIT);
  EXPECT_EQ(CS::ACK_REJECTED_BUSY, Resp::ACK_REJECTED_BUSY);
  EXPECT_EQ(CS::ACK_REJECTED_EPOCH, Resp::ACK_REJECTED_EPOCH);
  EXPECT_EQ(CS::ACK_REJECTED_INVALID_ARG, Resp::ACK_REJECTED_INVALID_ARG);
  EXPECT_EQ(CS::ACK_RT_TIMEOUT, Resp::ACK_RT_TIMEOUT);
  EXPECT_EQ(CS::ACK_OUTCOME_UNKNOWN, Resp::ACK_OUTCOME_UNKNOWN);

  // Exact POD ABI sizes and field offsets shared across C++ and Python ctypes.
  EXPECT_EQ(sizeof(JointStatePod), 208u);
  EXPECT_EQ(offsetof(JointStatePod, position), 0u);
  EXPECT_EQ(offsetof(JointStatePod, velocity), 48u);
  EXPECT_EQ(offsetof(JointStatePod, effort), 96u);
  EXPECT_EQ(offsetof(JointStatePod, gripper_position), 144u);
  EXPECT_EQ(offsetof(JointStatePod, gripper_velocity), 160u);
  EXPECT_EQ(offsetof(JointStatePod, ros_stamp_ns), 176u);
  EXPECT_EQ(offsetof(JointStatePod, steady_stamp_ns), 184u);
  EXPECT_EQ(offsetof(JointStatePod, sequence), 192u);
  EXPECT_EQ(offsetof(JointStatePod, valid), 200u);

  EXPECT_EQ(sizeof(VisualStatePod), 272u);
  EXPECT_EQ(sizeof(ShadowStatePod), 72u);
  EXPECT_EQ(sizeof(MousePerturbationPod), 128u);
  EXPECT_EQ(offsetof(MousePerturbationPod, issued_ns), 0u);
  EXPECT_EQ(offsetof(MousePerturbationPod, refpos), 8u);
  EXPECT_EQ(offsetof(MousePerturbationPod, refselpos), 32u);
  EXPECT_EQ(offsetof(MousePerturbationPod, refquat), 56u);
  EXPECT_EQ(offsetof(MousePerturbationPod, localpos), 88u);
  EXPECT_EQ(offsetof(MousePerturbationPod, localmass), 112u);
  EXPECT_EQ(offsetof(MousePerturbationPod, body_id), 120u);
  EXPECT_EQ(offsetof(MousePerturbationPod, active), 124u);

  EXPECT_EQ(sizeof(PerturbShmSegment), 256u);
  EXPECT_EQ(offsetof(PerturbShmSegment, mouse_perturbation), 64u);
  EXPECT_EQ(sizeof(SysIdSamplePod), 256u);
  EXPECT_EQ(offsetof(SysIdSamplePod, position), 64u);
  EXPECT_EQ(offsetof(SysIdSamplePod, gripper_acceleration), 240u);

  EXPECT_EQ(lite6_shm_joint_pod_size(), sizeof(JointStatePod));
  EXPECT_EQ(lite6_shm_sysid_pod_size(), sizeof(SysIdSamplePod));
}

// ---------------------------------------------------------------------------
// 2. Exhaustive Validation Boundary & NaN/±Inf Fuzzing Across Every Field
// ---------------------------------------------------------------------------
TEST(InterfacesIpcTest, ComplianceAndPayloadValidationFuzzing)
{
  const double nan_v = std::numeric_limits<double>::quiet_NaN();
  const double inf_v = std::numeric_limits<double>::infinity();
  const double ninf_v = -std::numeric_limits<double>::infinity();
  constexpr double kEps = 1e-6;

  // Default compliance settings must be valid.
  msg::ComplianceSettings def;
  EXPECT_TRUE(valid_compliance_settings(def));

  // Verify BOTH min and max inclusive boundaries on all 9 fields.
  {
    msg::ComplianceSettings lo;
    lo.joint_stiffness = contract::kMinJointStiffness;
    lo.joint_damping = contract::kMinJointDamping;
    lo.translation_stiffness = contract::kMinTranslationStiffness;
    lo.translation_damping = contract::kMinTranslationDamping;
    lo.rotation_stiffness = contract::kMinRotationStiffness;
    lo.rotation_damping = contract::kMinRotationDamping;
    lo.sensitivity = contract::kMinComplianceSensitivity;
    lo.nullspace_stiffness = contract::kMinNullspaceStiffness;
    lo.nullspace_damping = contract::kMinNullspaceDamping;
    EXPECT_TRUE(valid_compliance_settings(lo));

    msg::ComplianceSettings hi;
    hi.joint_stiffness = contract::kMaxJointStiffness;
    hi.joint_damping = contract::kMaxJointDamping;
    hi.translation_stiffness = contract::kMaxTranslationStiffness;
    hi.translation_damping = contract::kMaxTranslationDamping;
    hi.rotation_stiffness = contract::kMaxRotationStiffness;
    hi.rotation_damping = contract::kMaxRotationDamping;
    hi.sensitivity = contract::kMaxComplianceSensitivity;
    hi.nullspace_stiffness = contract::kMaxNullspaceStiffness;
    hi.nullspace_damping = contract::kMaxNullspaceDamping;
    EXPECT_TRUE(valid_compliance_settings(hi));
  }

  // Test below-min, above-max, NaN, +Inf, -Inf on EVERY one of the 9 ComplianceSettings fields.
  auto fuzz_field = [&](auto getter, double lo, double hi, const char * name) {
    for (const double bad_val : {lo - kEps, hi + kEps, nan_v, inf_v, ninf_v}) {
      msg::ComplianceSettings s;
      getter(s) = bad_val;
      EXPECT_FALSE(valid_compliance_settings(s)) << name << " val=" << bad_val;
    }
  };
  fuzz_field([](auto & s) -> double & { return s.joint_stiffness; },
    contract::kMinJointStiffness, contract::kMaxJointStiffness, "joint_stiffness");
  fuzz_field([](auto & s) -> double & { return s.joint_damping; },
    contract::kMinJointDamping, contract::kMaxJointDamping, "joint_damping");
  fuzz_field([](auto & s) -> double & { return s.translation_stiffness; },
    contract::kMinTranslationStiffness, contract::kMaxTranslationStiffness, "translation_stiffness");
  fuzz_field([](auto & s) -> double & { return s.translation_damping; },
    contract::kMinTranslationDamping, contract::kMaxTranslationDamping, "translation_damping");
  fuzz_field([](auto & s) -> double & { return s.rotation_stiffness; },
    contract::kMinRotationStiffness, contract::kMaxRotationStiffness, "rotation_stiffness");
  fuzz_field([](auto & s) -> double & { return s.rotation_damping; },
    contract::kMinRotationDamping, contract::kMaxRotationDamping, "rotation_damping");
  fuzz_field([](auto & s) -> double & { return s.sensitivity; },
    contract::kMinComplianceSensitivity, contract::kMaxComplianceSensitivity, "sensitivity");
  fuzz_field([](auto & s) -> double & { return s.nullspace_stiffness; },
    contract::kMinNullspaceStiffness, contract::kMaxNullspaceStiffness, "nullspace_stiffness");
  fuzz_field([](auto & s) -> double & { return s.nullspace_damping; },
    contract::kMinNullspaceDamping, contract::kMaxNullspaceDamping, "nullspace_damping");

  // ImpedanceTrajectoryPoint validation: every axis and every scalar field.
  auto make_valid_imp_pt = []() {
    msg::ImpedanceTrajectoryPoint pt;
    pt.translation_stiffness = {200.0, 200.0, 200.0};
    pt.translation_damping = {0.8, 0.8, 0.8};
    pt.rotation_stiffness = {10.0, 10.0, 10.0};
    pt.rotation_damping = {0.8, 0.8, 0.8};
    pt.nullspace_damping = 0.5;
    pt.nullspace_stiffness = 0.0;
    pt.wrench_ff = {
      contract::kMaxFeedforwardForceN, -contract::kMaxFeedforwardForceN, 0.0,
      contract::kMaxFeedforwardTorqueNm, -contract::kMaxFeedforwardTorqueNm, 0.0
    };
    return pt;
  };
  EXPECT_TRUE(valid_impedance_trajectory_gains(make_valid_imp_pt()));

  auto fuzz_imp_field = [&](auto getter, double lo, double hi, const char * name) {
    {
      auto pt = make_valid_imp_pt();
      getter(pt) = lo;
      EXPECT_TRUE(valid_impedance_trajectory_gains(pt)) << name << " lo=" << lo;
      getter(pt) = hi;
      EXPECT_TRUE(valid_impedance_trajectory_gains(pt)) << name << " hi=" << hi;
    }
    for (const double bad_val : {lo - kEps, hi + kEps, nan_v, inf_v, ninf_v}) {
      auto pt = make_valid_imp_pt();
      getter(pt) = bad_val;
      EXPECT_FALSE(valid_impedance_trajectory_gains(pt)) << name << " bad=" << bad_val;
    }
  };
  for (size_t ax = 0; ax < 3; ++ax) {
    fuzz_imp_field([ax](auto & p) -> double & { return p.translation_stiffness[ax]; },
      contract::kMinTranslationStiffness, contract::kMaxTranslationStiffness, "kt");
    fuzz_imp_field([ax](auto & p) -> double & { return p.translation_damping[ax]; },
      contract::kMinTranslationDamping, contract::kMaxTranslationDamping, "dt");
    fuzz_imp_field([ax](auto & p) -> double & { return p.rotation_stiffness[ax]; },
      contract::kMinRotationStiffness, contract::kMaxRotationStiffness, "kr");
    fuzz_imp_field([ax](auto & p) -> double & { return p.rotation_damping[ax]; },
      contract::kMinRotationDamping, contract::kMaxRotationDamping, "dr");
    fuzz_imp_field([ax](auto & p) -> double & { return p.wrench_ff[ax]; },
      -contract::kMaxFeedforwardForceN, contract::kMaxFeedforwardForceN, "force_ff");
    fuzz_imp_field([ax](auto & p) -> double & { return p.wrench_ff[ax + 3]; },
      -contract::kMaxFeedforwardTorqueNm, contract::kMaxFeedforwardTorqueNm, "torque_ff");
  }
  fuzz_imp_field([](auto & p) -> double & { return p.nullspace_damping; },
    contract::kMinNullspaceDamping, contract::kMaxNullspaceDamping, "nullspace_damping");
  fuzz_imp_field([](auto & p) -> double & { return p.nullspace_stiffness; },
    contract::kMinNullspaceStiffness, contract::kMaxNullspaceStiffness, "nullspace_stiffness");

  // Transition time.
  EXPECT_TRUE(valid_transition_time(contract::kMinTransitionTimeSec));
  EXPECT_TRUE(valid_transition_time(contract::kMaxTransitionTimeSec));
  EXPECT_FALSE(valid_transition_time(contract::kMinTransitionTimeSec - 1e-9));
  EXPECT_FALSE(valid_transition_time(contract::kMaxTransitionTimeSec + 1e-6));
  EXPECT_FALSE(valid_transition_time(nan_v));
  EXPECT_FALSE(valid_transition_time(inf_v));

  // Payload validation including spherical CoM radius, negative bounds, overflow & NaN/±Inf.
  EXPECT_TRUE(valid_payload_params(contract::kMinPayloadMassKg, {0.0, 0.0, 0.0}));
  EXPECT_TRUE(valid_payload_params(contract::kMaxPayloadMassKg, {contract::kMaxPayloadComRadiusM, 0.0, 0.0}));
  EXPECT_TRUE(valid_payload_params(contract::kMaxPayloadMassKg, {-contract::kMaxPayloadComRadiusM, 0.0, 0.0}));
  EXPECT_FALSE(valid_payload_params(contract::kMinPayloadMassKg - kEps, {0.0, 0.0, 0.0}));
  EXPECT_FALSE(valid_payload_params(contract::kMaxPayloadMassKg + kEps, {0.0, 0.0, 0.0}));
  EXPECT_FALSE(valid_payload_params(nan_v, {0.0, 0.0, 0.0}));
  EXPECT_FALSE(valid_payload_params(inf_v, {0.0, 0.0, 0.0}));
  EXPECT_FALSE(valid_payload_params(ninf_v, {0.0, 0.0, 0.0}));
  EXPECT_FALSE(valid_payload_params(0.3, {0.2, 0.2, 0.2}));
  EXPECT_FALSE(valid_payload_params(0.3, {1e200, 0.0, 0.0}));  // c*c overflows to +inf
  for (size_t ax = 0; ax < 3; ++ax) {
    for (const double bad_val : {nan_v, inf_v, ninf_v}) {
      std::array<double, 3> com{0.0, 0.0, 0.0};
      com[ax] = bad_val;
      EXPECT_FALSE(valid_payload_params(0.3, com));
    }
  }

  // ControllerCommand validation across ALL 10 command codes + out-of-range codes.
  using Cmd = srv::ControllerCommand::Request;
  {
    Cmd def_req;  // default command == CMD_NONE (0) must reject
    EXPECT_EQ(def_req.command, Cmd::CMD_NONE);
    EXPECT_FALSE(valid_controller_command(def_req));
  }
  for (const uint8_t simple_cmd : {
      Cmd::CMD_ENTER_NORMAL, Cmd::CMD_ESTOP, Cmd::CMD_CLEAR_ESTOP, Cmd::CMD_ENTER_SYSID})
  {
    Cmd req;
    req.command = simple_cmd;
    EXPECT_TRUE(valid_controller_command(req)) << "cmd=" << static_cast<int>(simple_cmd);
  }
  for (const uint8_t comp_cmd : {
      Cmd::CMD_ENTER_JOINT_IMPEDANCE, Cmd::CMD_ENTER_CARTESIAN_IMPEDANCE,
      Cmd::CMD_ENTER_TEACH, Cmd::CMD_UPDATE_COMPLIANCE_SETTINGS})
  {
    Cmd req;
    req.command = comp_cmd;
    EXPECT_TRUE(valid_controller_command(req)) << "cmd=" << static_cast<int>(comp_cmd);
    req.compliance.joint_stiffness = -1.0;
    EXPECT_FALSE(valid_controller_command(req)) << "cmd=" << static_cast<int>(comp_cmd);
  }
  {
    Cmd req;
    req.command = Cmd::CMD_SET_PAYLOAD;
    req.payload_mass = 0.3;
    req.payload_com_tcp = {0.0, 0.0, 0.05};
    EXPECT_TRUE(valid_controller_command(req));
    req.payload_mass = 0.99;
    EXPECT_FALSE(valid_controller_command(req));
    req.payload_mass = 0.3;
    req.payload_com_tcp = {0.35, 0.0, 0.0};
    EXPECT_FALSE(valid_controller_command(req));
  }
  for (const uint8_t bad_cmd : {static_cast<uint8_t>(10), static_cast<uint8_t>(255)}) {
    Cmd req;
    req.command = bad_cmd;
    EXPECT_FALSE(valid_controller_command(req));
  }
}

// ---------------------------------------------------------------------------
// 3. SeqLock Edge Cases & Barrier-Synchronized Multi-Reader Zero-Tear Stress
// ---------------------------------------------------------------------------
TEST(InterfacesIpcTest, SeqLockEdgeCasesAndConcurrentMultiReaderZeroTear)
{
  // A) Single-threaded edge cases: unwritten register, read_if_updated, clear, odd-seq recovery, retry cap.
  {
    ShmSeqRegister<MultiWordPod> edge;
    MultiWordPod out{};
    uint64_t seq = 0;
    EXPECT_FALSE(edge.read(out, seq));
    EXPECT_FALSE(edge.read_if_updated(out, seq));

    MultiWordPod v1{};
    v1.words[0] = 0x123456789ABCDEF0ULL;
    edge.write(v1);
    ASSERT_TRUE(edge.read_if_updated(out, seq));
    EXPECT_EQ(out.words[0], v1.words[0]);
    EXPECT_GT(seq, 0ULL);
    EXPECT_EQ(seq & 1ULL, 0ULL);
    // Unchanged seq must return false.
    EXPECT_FALSE(edge.read_if_updated(out, seq));

    // clear() writes zeroed POD and advances seq.
    edge.clear();
    ASSERT_TRUE(edge.read_if_updated(out, seq));
    for (size_t w = 0; w < 8; ++w) {
      EXPECT_EQ(out.words[w], 0ULL);
    }

    // Odd-seq (simulated crashed writer): read() exhausts max_retries without hanging;
    // subsequent write() recovers cleanly to an even committed sequence.
    edge.seq.store(seq + 1ULL, std::memory_order_release);
    uint64_t stuck_seq = 0;
    EXPECT_FALSE(edge.read(out, stuck_seq, /*max_retries=*/8));
    edge.write(v1);
    ASSERT_TRUE(edge.read(out, stuck_seq));
    EXPECT_EQ(stuck_seq & 1ULL, 0ULL);
    EXPECT_EQ(out.words[0], v1.words[0]);
  }

  // B) Barrier-synchronized 4-reader zero-tear torture test.
  //
  // A SeqLock favors its writer: read() retries while a write is in flight and gives up after
  // max_retries, so a writer that never pauses can starve the readers for its whole run. How many
  // reads complete during an unthrottled burst therefore depends on core placement, clock
  // frequency and scheduling, not on the register, and is recorded rather than asserted. The
  // writer instead pauses after every burst until each reader has validated the burst's final
  // snapshot: the readers still race the writer throughout every burst, yet each of them validates
  // at least kBursts snapshots on any machine, so the zero-tear and monotonicity checks can never
  // pass vacuously.
  ShmSeqRegister<MultiWordPod> reg;
  constexpr uint64_t kIterations = 120000;
  constexpr uint64_t kBurstWrites = 1000;
  static_assert(kIterations % kBurstWrites == 0, "the final write must end a burst");
  constexpr uint64_t kBursts = kIterations / kBurstWrites;
  constexpr int kReaders = 4;
  std::atomic<int> ready_readers{0};
  std::atomic<bool> start{false};
  std::atomic<bool> done{false};
  std::atomic<bool> rendezvous_timed_out{false};
  std::atomic<uint64_t> torn_reads{0};
  std::atomic<uint64_t> mid_burst_reads{0};
  std::atomic<uint64_t> non_strict_monotonic_reads{0};
  std::array<std::atomic<uint64_t>, kReaders> burst_end_reads{};
  std::array<std::atomic<uint64_t>, kReaders> last_validated_seq{};

  std::vector<std::thread> readers;
  readers.reserve(kReaders);
  for (int r = 0; r < kReaders; ++r) {
    readers.emplace_back([&, r]() {
      ready_readers.fetch_add(1, std::memory_order_release);
      while (!start.load(std::memory_order_acquire)) {
        cpu_relax();
      }
      uint64_t last_iter = 0;
      uint64_t last_seq = 0;
      while (!done.load(std::memory_order_acquire)) {
        MultiWordPod pod{};
        uint64_t seq = last_seq;
        if (reg.read_if_updated(pod, seq)) {
          const uint64_t base = pod.words[0] >> 8;
          if (base <= last_iter) {
            non_strict_monotonic_reads.fetch_add(1, std::memory_order_relaxed);
          }
          last_iter = base;
          last_seq = seq;
          for (size_t w = 0; w < 8; ++w) {
            const uint64_t expected = (base << 8) ^ (w * 0x9E3779B97F4A7C15ULL);
            if (pod.words[w] != expected) {
              torn_reads.fetch_add(1, std::memory_order_relaxed);
              break;
            }
          }
          if (base % kBurstWrites == 0) {
            burst_end_reads[r].fetch_add(1, std::memory_order_relaxed);
          } else {
            mid_burst_reads.fetch_add(1, std::memory_order_relaxed);
          }
          last_validated_seq[r].store(seq, std::memory_order_release);
        }
      }
    });
  }

  while (ready_readers.load(std::memory_order_acquire) < kReaders) {
    std::this_thread::yield();
  }
  start.store(true, std::memory_order_release);

  std::thread writer([&]() {
    // Generous failure-path guard so a broken register fails this test instead of hanging the
    // whole binary until the CTest timeout; with a correct register each rendezvous completes as
    // soon as the readers get CPU time.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    const auto all_readers_validated = [&](uint64_t committed_seq) {
      for (const auto & validated : last_validated_seq) {
        while (validated.load(std::memory_order_acquire) < committed_seq) {
          if (std::chrono::steady_clock::now() > deadline) {
            return false;
          }
          std::this_thread::yield();
        }
      }
      return true;
    };
    for (uint64_t iter = 1; iter <= kIterations; ++iter) {
      MultiWordPod pod;
      for (size_t w = 0; w < 8; ++w) {
        pod.words[w] = (iter << 8) ^ (w * 0x9E3779B97F4A7C15ULL);
      }
      reg.write(pod);
      // Rendezvous: hold the next burst until every reader has validated this committed snapshot.
      if (iter % kBurstWrites == 0 &&
          !all_readers_validated(reg.seq.load(std::memory_order_relaxed)))
      {
        rendezvous_timed_out.store(true, std::memory_order_relaxed);
        break;
      }
    }
    done.store(true, std::memory_order_release);
  });

  writer.join();
  for (auto & t : readers) {
    t.join();
  }

  RecordProperty("mid_burst_reads", std::to_string(mid_burst_reads.load()));
  ASSERT_FALSE(rendezvous_timed_out.load()) << "a reader never validated a committed snapshot";
  EXPECT_EQ(torn_reads.load(), 0ULL);
  EXPECT_EQ(non_strict_monotonic_reads.load(), 0ULL);
  // With the writer paused, a burst's final snapshot is the only one a reader can validate, and
  // strict monotonicity forbids validating it twice: each reader sees each burst end exactly once.
  for (int r = 0; r < kReaders; ++r) {
    EXPECT_EQ(burst_end_reads[r].load(), kBursts) << "reader " << r;
  }

  // Final value must match exact last iteration.
  MultiWordPod final_pod{};
  uint64_t seq = 0;
  ASSERT_TRUE(reg.read(final_pod, seq));
  for (size_t w = 0; w < 8; ++w) {
    EXPECT_EQ(final_pod.words[w], (kIterations << 8) ^ (w * 0x9E3779B97F4A7C15ULL));
  }
}

// ---------------------------------------------------------------------------
// 4. ShmSpscRing & Hardware SpscQueue + LatestSnapshot Concurrency Stress
// ---------------------------------------------------------------------------
TEST(InterfacesIpcTest, SpscRingBackpressureAndConcurrentLosslessStreaming)
{
  // Backpressure, null/zero guards, partial pop, discard_all & refill semantics.
  ShmSpscRing<uint64_t, 8> small_ring;
  for (uint64_t i = 0; i < 8; ++i) {
    EXPECT_TRUE(small_ring.push(i + 1));
  }
  EXPECT_FALSE(small_ring.push(999));
  EXPECT_EQ(small_ring.dropped.load(), 1ULL);

  uint64_t out[16]{};
  EXPECT_EQ(small_ring.pop_batch(nullptr, 4), 0u);
  EXPECT_EQ(small_ring.pop_batch(out, 0), 0u);
  EXPECT_EQ(small_ring.pop_batch(out, 3), 3u);
  EXPECT_EQ(out[0], 1ULL);
  EXPECT_EQ(out[1], 2ULL);
  EXPECT_EQ(out[2], 3ULL);

  small_ring.discard_all();
  EXPECT_EQ(small_ring.pop_batch(out, 16), 0u);
  EXPECT_EQ(small_ring.dropped.load(), 1ULL);  // dropped count persists across discard_all

  // Refill full capacity after discard_all and pop more than available.
  for (uint64_t i = 0; i < 8; ++i) {
    EXPECT_TRUE(small_ring.push(100 + i));
  }
  EXPECT_EQ(small_ring.pop_batch(out, 16), 8u);
  for (uint64_t i = 0; i < 8; ++i) {
    EXPECT_EQ(out[i], 100 + i);
  }

  // High-throughput lossless streaming across threads.
  ShmSpscRing<uint64_t, 1024> ring;
  constexpr uint64_t kCount = 200000;
  std::atomic<uint64_t> errors{0};

  std::thread prod([&]() {
    for (uint64_t i = 1; i <= kCount; ++i) {
      while (!ring.push(i)) {
        cpu_relax();
      }
    }
  });
  std::thread cons([&]() {
    uint64_t expected = 1;
    uint64_t batch[64];
    while (expected <= kCount) {
      const size_t n = ring.pop_batch(batch, 64);
      for (size_t i = 0; i < n; ++i) {
        if (batch[i] != expected) {
          errors.fetch_add(1, std::memory_order_relaxed);
        }
        ++expected;
      }
    }
  });
  prod.join();
  cons.join();
  EXPECT_EQ(errors.load(), 0ULL);
}

TEST(InterfacesIpcTest, HardwareSpscQueuePopDueAndTripleBufferStress)
{
  // A) SpscQueue: full capacity, rejection, FIFO pop(), pop_due(), wrap-around & reset().
  SpscQueue<TestStampItem, 8> q;
  TestStampItem item{};
  EXPECT_FALSE(q.pop(item));
  for (uint64_t i = 1; i <= 8; ++i) {
    EXPECT_TRUE(q.push({static_cast<int64_t>(i * 100), i}));
  }
  EXPECT_FALSE(q.push({900, 9}));  // full queue rejected

  // Positive FIFO pop() test across half the queue, then wrap-around.
  for (uint64_t i = 1; i <= 4; ++i) {
    ASSERT_TRUE(q.pop(item));
    EXPECT_EQ(item.payload, i);
  }
  for (uint64_t i = 9; i <= 12; ++i) {
    EXPECT_TRUE(q.push({static_cast<int64_t>(i * 100), i}));
  }
  EXPECT_FALSE(q.push({1300, 13}));
  q.reset();
  EXPECT_FALSE(q.pop(item));

  EXPECT_TRUE(q.push({100, 1}));
  EXPECT_TRUE(q.push({200, 2}));
  EXPECT_TRUE(q.push({300, 3}));
  EXPECT_FALSE(q.pop_due(50, item));
  ASSERT_TRUE(q.pop_due(100, item));
  EXPECT_EQ(item.payload, 1ULL);
  ASSERT_TRUE(q.pop_due(250, item));
  EXPECT_EQ(item.payload, 2ULL);
  EXPECT_FALSE(q.pop_due(250, item));
  ASSERT_TRUE(q.pop_due(300, item));
  EXPECT_EQ(item.payload, 3ULL);
  EXPECT_FALSE(q.pop(item));

  // Concurrent SpscQueue push vs pop_due stress.
  {
    SpscQueue<TestStampItem, 256> cq;
    constexpr uint64_t kMsgs = 50000;
    std::atomic<uint64_t> bad{0};
    std::thread p([&]() {
      for (uint64_t i = 1; i <= kMsgs; ++i) {
        while (!cq.push({static_cast<int64_t>(i * 10), i})) {
          cpu_relax();
        }
      }
    });
    std::thread c([&]() {
      uint64_t expected = 1;
      TestStampItem it{};
      while (expected <= kMsgs) {
        if (cq.pop_due(static_cast<int64_t>(expected * 10), it)) {
          if (it.payload != expected) {
            bad.fetch_add(1, std::memory_order_relaxed);
          }
          ++expected;
        }
      }
    });
    p.join();
    c.join();
    EXPECT_EQ(bad.load(), 0ULL);
  }

  // B) LatestSnapshot: initial default read, barrier-synchronized stress, final value & clean re-read.
  //
  // read() is wait-free, but nothing guarantees that the consumer is scheduled while an
  // unthrottled producer runs (on a loaded or single-core host it may not read at all), so the
  // number of reads is recorded rather than asserted. As in the SeqLock stress above, the producer
  // pauses after every burst until the consumer has read the burst's final snapshot, which
  // guarantees kBursts distinct validated snapshots on any machine.
  LatestSnapshot<MultiWordPod> snap;
  {
    const MultiWordPod init = snap.read();
    for (size_t w = 0; w < 8; ++w) {
      EXPECT_EQ(init.words[w], 0ULL);
    }
  }
  constexpr uint64_t kPubCount = 150000;
  constexpr uint64_t kBurstPubs = 1000;
  static_assert(kPubCount % kBurstPubs == 0, "the final publish must end a burst");
  constexpr uint64_t kBursts = kPubCount / kBurstPubs;
  std::atomic<bool> consumer_ready{false};
  std::atomic<bool> stop{false};
  std::atomic<bool> rendezvous_timed_out{false};
  std::atomic<uint64_t> torn{0};
  std::atomic<uint64_t> reads{0};
  std::atomic<uint64_t> burst_end_reads{0};
  std::atomic<uint64_t> latest_read{0};

  std::thread consumer([&]() {
    consumer_ready.store(true, std::memory_order_release);
    uint64_t prev = 0;
    while (!stop.load(std::memory_order_acquire)) {
      const MultiWordPod p = snap.read();
      const uint64_t k = p.words[0] / 17ULL;
      if (k > 0) {
        reads.fetch_add(1, std::memory_order_relaxed);
        if (k < prev) {
          torn.fetch_add(1, std::memory_order_relaxed);
        }
        if (k != prev && k % kBurstPubs == 0) {
          burst_end_reads.fetch_add(1, std::memory_order_relaxed);
        }
        prev = k;
        for (size_t w = 0; w < 8; ++w) {
          if (p.words[w] != k * 17ULL + w) {
            torn.fetch_add(1, std::memory_order_relaxed);
            break;
          }
        }
        latest_read.store(k, std::memory_order_release);
      }
    }
  });
  while (!consumer_ready.load(std::memory_order_acquire)) {
    std::this_thread::yield();
  }
  std::thread producer([&]() {
    // Failure-path guard, as in the SeqLock stress above.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    const auto consumer_has_read = [&](uint64_t k) {
      while (latest_read.load(std::memory_order_acquire) < k) {
        if (std::chrono::steady_clock::now() > deadline) {
          return false;
        }
        std::this_thread::yield();
      }
      return true;
    };
    for (uint64_t k = 1; k <= kPubCount; ++k) {
      MultiWordPod p;
      for (size_t w = 0; w < 8; ++w) {
        p.words[w] = k * 17ULL + w;
      }
      snap.publish(p);
      // Rendezvous: hold the next burst until the consumer has read this snapshot.
      if (k % kBurstPubs == 0 && !consumer_has_read(k)) {
        rendezvous_timed_out.store(true, std::memory_order_relaxed);
        break;
      }
    }
    stop.store(true, std::memory_order_release);
  });
  producer.join();
  consumer.join();
  RecordProperty("consumer_reads", std::to_string(reads.load()));
  ASSERT_FALSE(rendezvous_timed_out.load()) << "the consumer never read a published snapshot";
  EXPECT_EQ(torn.load(), 0ULL);
  // With the producer paused, a burst's final snapshot is the only new one the consumer can read.
  EXPECT_EQ(burst_end_reads.load(), kBursts);

  // Exact final value check and clean (kDirty == 0) repeated read.
  const MultiWordPod last1 = snap.read();
  const MultiWordPod last2 = snap.read();
  for (size_t w = 0; w < 8; ++w) {
    EXPECT_EQ(last1.words[w], kPubCount * 17ULL + w);
    EXPECT_EQ(last2.words[w], kPubCount * 17ULL + w);
  }
}

// ---------------------------------------------------------------------------
// 5. POSIX SHM Lifecycle, Multi-Producer Re-Attach, Corruption Preservation & C Bridge
// ---------------------------------------------------------------------------
TEST(InterfacesIpcTest, PosixShmLifecycleFreshnessAndIncompatibleRejection)
{
  const std::string ns = "ut_ipc_" + std::to_string(static_cast<unsigned long>(::getpid()));
  ScopedShmNamespace guard(ns);

  // Clock freshness boundary tests (both C++ and C bridge).
  EXPECT_GT(lite6_shm_steady_now_ns(), 0);
  EXPECT_FALSE(is_stamp_fresh(0, 1000, 100));
  EXPECT_FALSE(is_stamp_fresh(-10, 1000, 100));
  EXPECT_FALSE(is_stamp_fresh(1001, 1000, 100));
  EXPECT_TRUE(is_stamp_fresh(1000, 1000, 100));
  EXPECT_TRUE(is_stamp_fresh(900, 1000, 100));
  EXPECT_FALSE(is_stamp_fresh(899, 1000, 100));
  EXPECT_FALSE(is_stamp_fresh(950, 1000, -1));
  EXPECT_EQ(lite6_shm_is_stamp_fresh(950, 1000, 100), 1);
  EXPECT_EQ(lite6_shm_is_stamp_fresh(1001, 1000, 100), 0);

  EXPECT_STREQ(shm_open_status_name(ShmOpenStatus::OK), "OK");
  EXPECT_STREQ(shm_open_status_name(ShmOpenStatus::NOT_FOUND), "NOT_FOUND");
  EXPECT_STREQ(shm_open_status_name(ShmOpenStatus::INCOMPATIBLE), "INCOMPATIBLE");
  EXPECT_STREQ(shm_open_status_name(ShmOpenStatus::OS_ERROR), "OS_ERROR");

  // Read-only consumer before producer exists -> NOT_FOUND.
  ShmHandle<StateShmSegment> ro;
  EXPECT_EQ(ro.open_status(false), ShmOpenStatus::NOT_FOUND);
  EXPECT_EQ(ro.last_status(), ShmOpenStatus::NOT_FOUND);
  EXPECT_FALSE(ro.valid());

  // Producer creates segment, writes Joint, Visual, Shadow pods and visual_alive_ns.
  ShmHandle<StateShmSegment> rw;
  ASSERT_EQ(rw.open_status(true), ShmOpenStatus::OK);
  ASSERT_TRUE(rw.valid());

  JointStatePod jpod{};
  for (int i = 0; i < 6; ++i) {
    jpod.position[i] = 0.1 * (i + 1);
    jpod.velocity[i] = -0.05 * (i + 1);
    jpod.effort[i] = 2.5 * (i + 1);
  }
  jpod.steady_stamp_ns = steady_now_ns();
  jpod.sequence = 42;
  jpod.valid = 1;
  rw->joint_state.write(jpod);

  VisualStatePod vpod{};
  vpod.simulation_time = 1.25;
  vpod.steps = 12500;
  vpod.active = 1;
  vpod.valid = 1;
  rw->visual_state.write(vpod);

  ShadowStatePod spod{};
  spod.position[2] = 0.77;
  spod.controller_epoch = 9001;
  spod.valid = 1;
  rw->shadow_state.write(spod);
  rw->visual_alive_ns.store(jpod.steady_stamp_ns, std::memory_order_release);

  // Second writable producer (e.g. Lite6CTCController attaching alongside Lite6MujocoSystem)
  // MUST attach cleanly and preserve all existing state without zeroing!
  ShmHandle<StateShmSegment> rw2;
  ASSERT_TRUE(rw2.open(true));
  {
    JointStatePod jcheck{};
    ShadowStatePod scheck{};
    VisualStatePod vcheck{};
    uint64_t seq = 0;
    ASSERT_TRUE(rw2->joint_state.read(jcheck, seq));
    EXPECT_EQ(jcheck.sequence, 42ULL);
    ASSERT_TRUE(rw2->shadow_state.read(scheck, seq));
    EXPECT_DOUBLE_EQ(scheck.position[2], 0.77);
    ASSERT_TRUE(rw2->visual_state.read(vcheck, seq));
    EXPECT_EQ(vcheck.steps, 12500ULL);
    EXPECT_EQ(rw2->visual_alive_ns.load(std::memory_order_acquire), jpod.steady_stamp_ns);
  }

  // Test ShmHandle move constructor & move assignment.
  ShmHandle<StateShmSegment> rw_moved(std::move(rw2));
  EXPECT_FALSE(rw2.valid());
  EXPECT_TRUE(rw_moved.valid());
  ShmHandle<StateShmSegment> rw_assigned;
  rw_assigned = std::move(rw_moved);
  EXPECT_FALSE(rw_moved.valid());
  EXPECT_TRUE(rw_assigned.valid());
  rw_assigned.close();

  // Read-only consumer attaches cleanly and observes exact POD.
  ASSERT_EQ(ro.open_status(false), ShmOpenStatus::OK);
  JointStatePod jread{};
  uint64_t seq = 0;
  ASSERT_TRUE(ro->joint_state.read(jread, seq));
  EXPECT_EQ(jread.sequence, 42ULL);
  EXPECT_EQ(jread.valid, 1U);
  for (int i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(jread.position[i], jpod.position[i]);
    EXPECT_DOUBLE_EQ(jread.velocity[i], jpod.velocity[i]);
    EXPECT_DOUBLE_EQ(jread.effort[i], jpod.effort[i]);
  }
  ro.close();
  rw.close();

  // Test PerturbShmSegment & SysIdShmSegment handles.
  {
    ShmHandle<PerturbShmSegment> p_rw, p_ro;
    EXPECT_EQ(p_ro.open_status(false), ShmOpenStatus::NOT_FOUND);
    ASSERT_EQ(p_rw.open_status(true), ShmOpenStatus::OK);
    MousePerturbationPod mpod{};
    mpod.issued_ns = steady_now_ns();
    mpod.body_id = 7;
    mpod.active = 1;
    mpod.localmass = 1.5;
    p_rw->mouse_perturbation.write(mpod);
    ASSERT_EQ(p_ro.open_status(false), ShmOpenStatus::OK);
    MousePerturbationPod mread{};
    uint64_t mseq = 0;
    ASSERT_TRUE(p_ro->mouse_perturbation.read(mread, mseq));
    EXPECT_EQ(mread.body_id, 7);
    EXPECT_DOUBLE_EQ(mread.localmass, 1.5);
  }

  // Test all extern "C" bridge functions for state & sysid segments (including nullptr/valid==0 guards).
  {
    EXPECT_EQ(lite6_shm_unlink_region(nullptr), -1);
    EXPECT_EQ(lite6_shm_read_joint_state(nullptr, &jread, &seq), 0);

    int st_code = -1;
    void * c_state = lite6_shm_state_open_ex(0, &st_code);
    ASSERT_NE(c_state, nullptr);
    EXPECT_EQ(st_code, static_cast<int>(ShmOpenStatus::OK));
    JointStatePod c_jpod{};
    uint64_t c_seq = 0;
    EXPECT_EQ(lite6_shm_read_joint_state(c_state, &c_jpod, &c_seq), 1);
    EXPECT_EQ(c_jpod.sequence, 42ULL);
    EXPECT_EQ(lite6_shm_read_joint_state(c_state, nullptr, &c_seq), 0);
    lite6_shm_state_close(c_state);

    // State with valid == 0 must return 0 from lite6_shm_read_joint_state.
    void * c_state_rw = lite6_shm_state_open(1);
    ASSERT_NE(c_state_rw, nullptr);
    {
      ShmHandle<StateShmSegment> tmp_rw;
      ASSERT_TRUE(tmp_rw.open(true));
      JointStatePod inv{};
      inv.valid = 0;
      tmp_rw->joint_state.write(inv);
    }
    EXPECT_EQ(lite6_shm_read_joint_state(c_state_rw, &c_jpod, &c_seq), 0);
    lite6_shm_state_close(c_state_rw);

    // SysID C bridge lifecycle: open, set_active, push from C++ handle, pop_batch, discard_all, dropped.
    int sys_st = -1;
    void * c_sys = lite6_shm_sysid_open_ex(1, &sys_st);
    ASSERT_NE(c_sys, nullptr);
    EXPECT_EQ(sys_st, static_cast<int>(ShmOpenStatus::OK));
    const int64_t hb = steady_now_ns();
    lite6_shm_sysid_set_active(c_sys, 1, hb);

    ShmHandle<SysIdShmSegment> sys_cpp;
    ASSERT_EQ(sys_cpp.open_status(true), ShmOpenStatus::OK);
    EXPECT_EQ(sys_cpp->consumer_active.load(std::memory_order_acquire), 1U);
    EXPECT_EQ(sys_cpp->consumer_heartbeat_ns.load(std::memory_order_acquire), hb);
    for (uint64_t k = 1; k <= 5; ++k) {
      SysIdSamplePod s{};
      s.step = k * 10;
      s.simulation_time = 0.001 * k;
      ASSERT_TRUE(sys_cpp->ring.push(s));
    }
    SysIdSamplePod popped[8]{};
    EXPECT_EQ(lite6_shm_sysid_pop_batch(c_sys, popped, 2), 2u);
    EXPECT_EQ(popped[0].step, 10ULL);
    EXPECT_EQ(popped[1].step, 20ULL);
    lite6_shm_sysid_discard_all(c_sys);
    EXPECT_EQ(lite6_shm_sysid_pop_batch(c_sys, popped, 8), 0u);
    EXPECT_EQ(lite6_shm_sysid_dropped(c_sys), 0ULL);
    lite6_shm_sysid_set_active(c_sys, 0, 0);
    EXPECT_EQ(sys_cpp->consumer_active.load(std::memory_order_acquire), 0U);
    lite6_shm_sysid_close(c_sys);

    // Null guards on C sysid API.
    lite6_shm_sysid_set_active(nullptr, 1, 0);
    lite6_shm_sysid_discard_all(nullptr);
    EXPECT_EQ(lite6_shm_sysid_pop_batch(nullptr, popped, 8), 0u);
    EXPECT_EQ(lite6_shm_sysid_dropped(nullptr), 0ULL);
    void * c_sys2 = lite6_shm_sysid_open(0);
    ASSERT_NE(c_sys2, nullptr);
    lite6_shm_sysid_close(c_sys2);
  }

  // Corrupt magic/version/size_bytes/init_state -> INCOMPATIBLE AND never truncates/modifies live memory!
  const std::string region_name = build_expected_region_name(ns, "state");
  auto corrupt_header_and_check = [&](auto mutator) {
    const int fd = ::shm_open(region_name.c_str(), O_RDWR, 0600);
    ASSERT_GE(fd, 0);
    void * map = ::mmap(nullptr, sizeof(StateShmSegment), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ASSERT_NE(map, MAP_FAILED);
    auto * hdr = static_cast<ShmHeader *>(map);
    const uint32_t saved_magic = hdr->magic;
    const uint32_t saved_ver = hdr->version;
    const uint64_t saved_sz = hdr->size_bytes;
    const uint32_t saved_init = hdr->init_state.load();
    mutator(hdr);
    const uint32_t mutated_magic = hdr->magic;
    ::munmap(map, sizeof(StateShmSegment));
    ::close(fd);

    ShmHandle<StateShmSegment> bad_ro, bad_rw;
    EXPECT_EQ(bad_ro.open_status(false), ShmOpenStatus::INCOMPATIBLE);
    EXPECT_EQ(bad_rw.open_status(true), ShmOpenStatus::INCOMPATIBLE);

    // Verify file size and header were NOT truncated or overwritten by bad_rw.
    const int fd2 = ::shm_open(region_name.c_str(), O_RDWR, 0600);
    ASSERT_GE(fd2, 0);
    struct stat st{};
    ASSERT_EQ(::fstat(fd2, &st), 0);
    EXPECT_EQ(static_cast<size_t>(st.st_size), sizeof(StateShmSegment));
    void * map2 = ::mmap(nullptr, sizeof(StateShmSegment), PROT_READ | PROT_WRITE, MAP_SHARED, fd2, 0);
    ASSERT_NE(map2, MAP_FAILED);
    auto * hdr2 = static_cast<ShmHeader *>(map2);
    EXPECT_EQ(hdr2->magic, mutated_magic);
    // Restore valid header for next case.
    hdr2->magic = saved_magic;
    hdr2->version = saved_ver;
    hdr2->size_bytes = saved_sz;
    hdr2->init_state.store(saved_init, std::memory_order_release);
    ::munmap(map2, sizeof(StateShmSegment));
    ::close(fd2);
  };
  corrupt_header_and_check([](ShmHeader * h) { h->magic = 0xDEADBEEFU; });
  corrupt_header_and_check([](ShmHeader * h) { h->version = kShmVersion + 1; });
  corrupt_header_and_check([](ShmHeader * h) { h->size_bytes = sizeof(StateShmSegment) - 64; });
  corrupt_header_and_check([](ShmHeader * h) { h->init_state.store(1U, std::memory_order_release); });

  // Wrong backing file size -> INCOMPATIBLE without truncating backing file!
  {
    ScopedShmNamespace sz_guard(ns + "_wrongsz");
    const std::string wrong_name = build_expected_region_name(ns + "_wrongsz", "state");
    const int fd = ::shm_open(wrong_name.c_str(), O_CREAT | O_RDWR, 0600);
    ASSERT_GE(fd, 0);
    ASSERT_EQ(::ftruncate(fd, 128), 0);
    ::close(fd);
    ShmHandle<StateShmSegment> bad_ro, bad_rw;
    EXPECT_EQ(bad_ro.open_status(false), ShmOpenStatus::INCOMPATIBLE);
    EXPECT_EQ(bad_rw.open_status(true), ShmOpenStatus::INCOMPATIBLE);
    const int fd2 = ::shm_open(wrong_name.c_str(), O_RDONLY, 0);
    ASSERT_GE(fd2, 0);
    struct stat st{};
    ASSERT_EQ(::fstat(fd2, &st), 0);
    EXPECT_EQ(st.st_size, 128);  // untouched
    ::close(fd2);
  }

  // Zero-byte backing file: RO -> NOT_FOUND, RW -> initializes cleanly.
  {
    ScopedShmNamespace zero_guard(ns + "_zero");
    const std::string zero_name = build_expected_region_name(ns + "_zero", "state");
    const int fd = ::shm_open(zero_name.c_str(), O_CREAT | O_RDWR, 0600);
    ASSERT_GE(fd, 0);
    ::close(fd);
    ShmHandle<StateShmSegment> z_ro, z_rw;
    EXPECT_EQ(z_ro.open_status(false), ShmOpenStatus::NOT_FOUND);
    EXPECT_EQ(z_rw.open_status(true), ShmOpenStatus::OK);
  }

  // Namespace sanitization security boundary (path traversal stripped, length capped at 48).
  {
    ScopedShmNamespace trav_guard("../../" + ns + "_etc/passwd_ok");
    ShmHandle<StateShmSegment> h;
    ASSERT_EQ(h.open_status(true), ShmOpenStatus::OK);
    const std::string expected = build_expected_region_name(ns + "_etcpasswd_ok", "state");
    const int fd = ::shm_open(expected.c_str(), O_RDONLY, 0);
    EXPECT_GE(fd, 0);
    if (fd >= 0) {
      ::close(fd);
    }
  }
  {
    const std::string long_namespace = ns + std::string(80, 'a');
    ScopedShmNamespace long_guard(long_namespace);
    ShmHandle<StateShmSegment> h;
    ASSERT_EQ(h.open_status(true), ShmOpenStatus::OK);
    const std::string expected = build_expected_region_name(long_namespace.substr(0, 48), "state");
    const int fd = ::shm_open(expected.c_str(), O_RDONLY, 0);
    EXPECT_GE(fd, 0);
    if (fd >= 0) {
      ::close(fd);
    }
  }
}

}  // namespace

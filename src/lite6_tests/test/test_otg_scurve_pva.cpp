#include <gtest/gtest.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "lite6_kinematics/kinematics_engine.hpp"
#include "lite6_studio_planner/joint_pva_solver.hpp"
#include "lite6_studio_planner/s_curve_solver.hpp"
#include "lite6_studio_planner/third_order_otg.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace
{

using namespace lite6_studio_planner;
using namespace lite6_studio_planner::otg;

void verify_axis_profile_strict(
  const AxisProfile & prof,
  const AxisState & s0,
  const AxisState & sf,
  const AxisLimits & lim,
  bool check_pos_target = true)
{
  ASSERT_FALSE(prof.empty());
  ASSERT_TRUE(std::isfinite(prof.duration));
  ASSERT_GE(prof.duration, 0.0);
  ASSERT_EQ(prof.t_cum.size(), prof.phases.size() + 1);
  EXPECT_DOUBLE_EQ(prof.t_cum.front(), 0.0);
  EXPECT_NEAR(prof.t_cum.back(), prof.duration, 1e-9);

  // 1. Phase-seam continuity audit across every internal phase boundary.
  for (size_t i = 0; i < prof.phases.size(); ++i) {
    const auto & ph = prof.phases[i];
    ASSERT_GE(ph.dt, -1e-12);
    EXPECT_NEAR(prof.t_cum[i + 1] - prof.t_cum[i], ph.dt, 1e-9);
    const double dt = ph.dt;
    const double q_end = ph.q0 + dt * (ph.v0 + dt * (0.5 * ph.a0 + (1.0 / 6.0) * ph.j * dt));
    const double v_end = ph.v0 + dt * (ph.a0 + 0.5 * ph.j * dt);
    const double a_end = ph.a0 + ph.j * dt;
    if (i + 1 < prof.phases.size()) {
      const auto & next = prof.phases[i + 1];
      EXPECT_NEAR(q_end, next.q0, 1e-6) << "phase seam " << i;
      EXPECT_NEAR(v_end, next.v0, 1e-6) << "phase seam " << i;
      EXPECT_NEAR(a_end, next.a0, 1e-5) << "phase seam " << i;
    } else {
      EXPECT_NEAR(q_end, prof.qf, 1e-6);
      EXPECT_NEAR(v_end, prof.vf, 1e-6);
      EXPECT_NEAR(a_end, prof.af, 1e-5);
    }
  }

  double q = 0.0, v = 0.0, a = 0.0, j = 0.0;
  prof.eval(0.0, q, v, a, j);
  EXPECT_NEAR(q, s0.q, 1e-6);
  EXPECT_NEAR(v, s0.v, 1e-6);
  EXPECT_NEAR(a, s0.a, 1e-5);

  prof.eval(prof.duration, q, v, a, j);
  if (check_pos_target) {
    EXPECT_NEAR(q, sf.q, 1e-5);
  }
  EXPECT_NEAR(v, sf.v, 1e-5);
  EXPECT_NEAR(a, sf.a, 1e-4);

  // 2. Dense kinematic, asymmetric-limit, trapezoidal FD & extrema audit.
  const int steps = std::max(40, static_cast<int>(std::ceil(prof.duration / 0.002)));
  double prev_q = s0.q;
  double prev_v = s0.v;
  double prev_a = s0.a;
  double prev_t = 0.0;
  double dense_min_q = s0.q;
  double dense_max_q = s0.q;

  for (int k = 0; k <= steps; ++k) {
    const double t = (k == steps) ? prof.duration : (prof.duration * k / steps);
    prof.eval(t, q, v, a, j);
    ASSERT_TRUE(std::isfinite(q) && std::isfinite(v) && std::isfinite(a) && std::isfinite(j));
    dense_min_q = std::min(dense_min_q, q);
    dense_max_q = std::max(dense_max_q, q);

    if (std::isfinite(lim.q_min)) {
      EXPECT_GE(q, lim.q_min - 1e-5) << "t=" << t;
    }
    if (std::isfinite(lim.q_max)) {
      EXPECT_LE(q, lim.q_max + 1e-5) << "t=" << t;
    }
    EXPECT_GE(v, lim.v_min - 1e-4) << "t=" << t;
    EXPECT_LE(v, lim.v_max + 1e-4) << "t=" << t;
    EXPECT_GE(a, lim.a_min - 1e-3) << "t=" << t;
    EXPECT_LE(a, lim.a_max + 1e-3) << "t=" << t;
    EXPECT_LE(std::abs(j), lim.j_max + 1e-2) << "t=" << t;

    if (k > 0) {
      const double dt = t - prev_t;
      if (dt > 1e-9) {
        const double dq_fd = (q - prev_q) / dt;
        const double dv_fd = (v - prev_v) / dt;
        // Trapezoidal consistency checks preserve asymmetric bounds and catch discontinuities.
        const double max_a_mag = std::max(std::abs(lim.a_min), std::abs(lim.a_max));
        EXPECT_NEAR(dq_fd, 0.5 * (v + prev_v), max_a_mag * dt * 0.5 + 5e-4) << "t=" << t;
        EXPECT_NEAR(dv_fd, 0.5 * (a + prev_a), lim.j_max * dt * 0.5 + 5e-3) << "t=" << t;
        EXPECT_GE(dq_fd, lim.v_min - 1e-3) << "t=" << t;
        EXPECT_LE(dq_fd, lim.v_max + 1e-3) << "t=" << t;
        EXPECT_GE(dv_fd, lim.a_min - 5e-2) << "t=" << t;
        EXPECT_LE(dv_fd, lim.a_max + 5e-2) << "t=" << t;
      }
    }
    prev_q = q;
    prev_v = v;
    prev_a = a;
    prev_t = t;
  }

  // 3. Verify reported PositionExtrema match dense samples and evaluate accurately.
  if (std::isfinite(prof.extrema.min) && std::isfinite(prof.extrema.max)) {
    EXPECT_LE(prof.extrema.min, dense_min_q + 2e-4);
    EXPECT_GE(prof.extrema.max, dense_max_q - 2e-4);
    double qe = 0.0, ve = 0.0, ae = 0.0, je = 0.0;
    prof.eval(prof.extrema.t_min, qe, ve, ae, je);
    EXPECT_NEAR(qe, prof.extrema.min, 1e-5);
    prof.eval(prof.extrema.t_max, qe, ve, ae, je);
    EXPECT_NEAR(qe, prof.extrema.max, 1e-5);
  }
}

// ---------------------------------------------------------------------------
// 1. 7-Segment Double-S S-Curve Across ALL Regimes (Zero, Micro, Velocity-Limited,
//    Accel-Limited, Cruise) & MultiAxisSCurve Collinearity / Progress Audit
// ---------------------------------------------------------------------------
TEST(OtgScurvePvaTest, SingleAndMultiAxisSCurveAllRegimes)
{
  // A) Zero displacement.
  SingleAxisSCurve sc;
  sc.build(1.23, 1.23, 3.0, 10.0, 100.0);
  EXPECT_DOUBLE_EQ(sc.duration(), 0.0);
  {
    double p = 0.0, v = 0.0, a = 0.0, j = 0.0;
    sc.eval(0.0, p, v, a, j);
    EXPECT_DOUBLE_EQ(p, 1.23);
    EXPECT_DOUBLE_EQ(v, 0.0);
    EXPECT_DOUBLE_EQ(a, 0.0);
  }

  // B) All 4 non-trivial regimes, including explicit velocity-limited (v_max * j_max < a_max^2)
  //    both with cruise and triangular velocity!
  struct SCurveCase {
    double dist;
    double v_max;
    double a_max;
    double j_max;
    const char * label;
  };
  const std::vector<SCurveCase> cases = {
    {1e-5, 2.5, 8.0, 120.0, "micro_positive"},
    {-1e-4, 2.5, 8.0, 120.0, "micro_negative"},
    {0.005, 2.5, 8.0, 120.0, "jerk_triangular"},
    {-0.08, 2.5, 8.0, 120.0, "accel_no_cruise"},
    {0.5, 2.5, 8.0, 120.0, "accel_cruise_pos"},
    {-4.2, 2.5, 8.0, 120.0, "accel_cruise_neg"},
    {1.0, 1.0, 10.0, 50.0, "vel_limited_cruise"},       // v*j = 50 < a^2 = 100
    {-0.05, 1.0, 10.0, 50.0, "vel_limited_triangular"}, // v*j = 50 < a^2 = 100, short dist
  };

  for (const auto & tc : cases) {
    SCOPED_TRACE(tc.label);
    sc.build(0.5, 0.5 + tc.dist, tc.v_max, tc.a_max, tc.j_max);
    ASSERT_GT(sc.duration(), 0.0);

    double p = 0.0, v = 0.0, a = 0.0, j = 0.0;
    sc.eval(0.0, p, v, a, j);
    EXPECT_NEAR(p, 0.5, 1e-10);
    EXPECT_NEAR(v, 0.0, 1e-10);
    EXPECT_NEAR(a, 0.0, 1e-10);

    // Evaluate just BEFORE duration (duration - 1e-9) to bypass hardcoded t >= total_time_ clamping!
    sc.eval(std::max(0.0, sc.duration() - 1e-9), p, v, a, j);
    EXPECT_NEAR(p, 0.5 + tc.dist, 1e-6);
    EXPECT_NEAR(v, 0.0, 1e-5);
    EXPECT_NEAR(a, 0.0, 1e-4);

    const int n = std::max(60, static_cast<int>(std::ceil(sc.duration() / 0.001)));
    double prev_p = 0.5, prev_v = 0.0, prev_a = 0.0, prev_t = 0.0;
    for (int k = 0; k <= n; ++k) {
      const double t = sc.duration() * k / n;
      sc.eval(t, p, v, a, j);
      EXPECT_LE(std::abs(v), tc.v_max + 1e-5);
      EXPECT_LE(std::abs(a), tc.a_max + 1e-4);
      EXPECT_LE(std::abs(j), tc.j_max + 1e-3);
      if (k > 0) {
        const double dt = t - prev_t;
        EXPECT_NEAR((p - prev_p) / dt, 0.5 * (v + prev_v), tc.a_max * dt * 0.5 + 1e-4);
        EXPECT_NEAR((v - prev_v) / dt, 0.5 * (a + prev_a), tc.j_max * dt * 0.5 + 1e-3);
      }
      prev_p = p;
      prev_v = v;
      prev_a = a;
      prev_t = t;
    }
  }

  // C) MultiAxisSCurve: zero-displacement, 1 ms tick rounding, interior collinearity,
  //    progress(t) monotonicity & scaled limit compliance.
  std::array<lite6_kinematics::JointLimit, 6> lims{};
  for (size_t i = 0; i < 6; ++i) {
    lims[i] = {-3.14, 3.14, 3.14, 8.0 + 2.0 * i, 200.0};
  }
  const std::array<double, 6> q0{0.0, 0.2, 1.0, -0.5, 0.4, 0.0};
  const std::array<double, 6> q1{1.2, -0.7, 2.4, 1.8, -0.9, 2.5};

  MultiAxisSCurve zero_multi;
  zero_multi.build(q0, q0, lims, 0.8, 0.7, 0.9);
  EXPECT_GE(zero_multi.duration(), 0.0);
  EXPECT_LE(zero_multi.duration(), 0.001 + 1e-9);
  {
    std::array<double, 6> q{}, dq{}, ddq{}, jrk{};
    zero_multi.eval(zero_multi.duration(), q, dq, ddq, jrk);
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_NEAR(q[i], q0[i], 1e-12);
      EXPECT_DOUBLE_EQ(dq[i], 0.0);
      EXPECT_DOUBLE_EQ(ddq[i], 0.0);
    }
  }

  MultiAxisSCurve multi;
  const double vs = 0.8, as = 0.7, js = 0.9;
  multi.build(q0, q1, lims, vs, as, js);
  ASSERT_GT(multi.duration(), 0.0);
  const double ticks = multi.duration() * 1000.0;
  EXPECT_NEAR(ticks, std::round(ticks), 1e-9);

  double prev_s = -1.0;
  const int n_steps = static_cast<int>(std::llround(ticks));
  for (int k = 0; k <= n_steps; ++k) {
    const double t = k * 0.001;
    const double s = multi.progress(t);
    EXPECT_GE(s, prev_s - 1e-12);
    EXPECT_GE(s, -1e-12);
    EXPECT_LE(s, 1.0 + 1e-12);
    prev_s = s;

    std::array<double, 6> q{}, dq{}, ddq{}, jrk{};
    multi.eval(t, q, dq, ddq, jrk);
    for (size_t i = 0; i < 6; ++i) {
      // Exact straight-line joint collinearity: q(t) == q0 + (q1 - q0) * s(t).
      EXPECT_NEAR(q[i], q0[i] + (q1[i] - q0[i]) * s, 1e-9);
      EXPECT_LE(std::abs(dq[i]), lims[i].max_vel * vs + 1e-5);
      EXPECT_LE(std::abs(ddq[i]), lims[i].max_acc * as + 1e-4);
      EXPECT_LE(std::abs(jrk[i]), lims[i].max_jerk * js + 1e-3);
    }
  }
  EXPECT_NEAR(multi.progress(0.0), 0.0, 1e-12);
  EXPECT_NEAR(multi.progress(multi.duration()), 1.0, 1e-12);
}

// ---------------------------------------------------------------------------
// 2. OTG Primitives: Excursion Formulas, Max-Speed-for-Distance, Validation Tags,
//    Feasible Projection, Displacement Bounds & Velocity Control Primitives
// ---------------------------------------------------------------------------
TEST(OtgScurvePvaTest, OtgPrimitivesValidationTagsDisplacementBoundsAndVelocity)
{
  const AxisLimits lim{-1.0, 1.0, -3.0, 3.0, -8.0, 8.0, 80.0};

  // A) max_speed_for_distance exact inverse of braking to (v=0, a=0), plus exact relation to
  //    min_upper_excursion (which stops at v=0 with free a<=0).
  {
    const double ab = 8.0;
    const double jm = 80.0;
    const double d_crit = (ab * ab * ab) / (jm * jm);
    const AxisLimits stop_lim{
      -100.0, 100.0, -100.0, 100.0, -ab, ab, jm};
    for (const double d : {0.0, 1e-4, 0.01, 0.1, 0.8, 5.0}) {
      const double v = max_speed_for_distance(d, ab, jm);
      ASSERT_GE(v, 0.0);
      if (d > 0.0) {
        AxisProfile stop_prof;
        ASSERT_TRUE(solve_axis_velocity_min_time({0.0, v, 0.0}, 0.0, 0.0, stop_lim, stop_prof));
        double q_end = 0.0, v_end = 0.0, a_end = 0.0, j_end = 0.0;
        stop_prof.eval(stop_prof.duration, q_end, v_end, a_end, j_end);
        EXPECT_NEAR(q_end, d, 1e-9) << "d=" << d;
        EXPECT_NEAR(v_end, 0.0, 1e-9) << "d=" << d;
        EXPECT_NEAR(a_end, 0.0, 1e-9) << "d=" << d;
      }
      const double stop_excursion = min_upper_excursion(0.0, v, 0.0, -ab, jm);
      const double expected_exc = (d <= d_crit)
        ? (2.0 * std::sqrt(2.0) / 3.0) * d
        : (d - (ab * ab * ab) / (24.0 * jm * jm));
      EXPECT_NEAR(stop_excursion, expected_exc, 1e-9) << "d=" << d;
      EXPECT_LE(stop_excursion, d + 1e-12) << "d=" << d;
      const double lower_stop = max_lower_excursion(0.0, -v, 0.0, ab, jm);
      EXPECT_NEAR(lower_stop, -expected_exc, 1e-9) << "d=" << d;
    }
  }

  // B) All 8 validate_axis_state error tags explicitly exercised.
  const char * tag = nullptr;
  EXPECT_FALSE(validate_axis_state({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, lim, true, true, &tag));
  EXPECT_STREQ(tag, "NONFINITE");

  EXPECT_FALSE(validate_axis_state({1.05, 0.0, 0.0}, lim, true, true, &tag));
  EXPECT_STREQ(tag, "POS_LIMIT");

  EXPECT_FALSE(validate_axis_state({0.0, 3.2, 0.0}, lim, true, true, &tag));
  EXPECT_STREQ(tag, "VEL_LIMIT");

  EXPECT_FALSE(validate_axis_state({0.0, 0.0, -8.5}, lim, true, true, &tag));
  EXPECT_STREQ(tag, "ACC_LIMIT");

  // VEL_REACH_FWD: v + a^2/(2*j) > v_max -> 2.8 + 64/160 = 3.2 > 3.0.
  EXPECT_FALSE(validate_axis_state({0.0, 2.8, 8.0}, lim, true, false, &tag));
  EXPECT_STREQ(tag, "VEL_REACH_FWD");

  // POS_BRAKE_FWD: close to q_max with fast positive velocity -> cannot stop before q_max = 1.0.
  EXPECT_FALSE(validate_axis_state({0.95, 2.0, 0.0}, lim, true, false, &tag));
  EXPECT_STREQ(tag, "POS_BRAKE_FWD");

  // VEL_REACH_REV: a < 0 and v + a^2/(2*j) > v_max -> 2.8 + 64/160 = 3.2 > 3.0.
  EXPECT_FALSE(validate_axis_state({0.0, 2.8, -8.0}, lim, false, true, &tag));
  EXPECT_STREQ(tag, "VEL_REACH_REV");

  // POS_BRAKE_REV: close to q_max with fast negative velocity -> cannot have arrived without breaching q_max!
  EXPECT_FALSE(validate_axis_state({0.95, -2.0, 0.0}, lim, false, true, &tag));
  EXPECT_STREQ(tag, "POS_BRAKE_REV");

  // C) project_state_feasible projects wild infeasible states into strictly forward+reverse feasible set.
  for (const double q : {-0.98, -0.5, 0.0, 0.85, 0.99}) {
    double v = 5.0;
    double a = 15.0;
    project_state_feasible(q, v, a, lim, 0.95);
    EXPECT_TRUE(validate_axis_state({q, v, a}, lim, true, true, &tag)) << "q=" << q << " tag=" << (tag ? tag : "");
  }

  // D) compute_displacement_bounds: verify [dp_min, dp_max] and achieving profiles.
  {
    const AxisState s0{0.1, 0.8, 1.5};
    const AxisState sf{0.0, -0.5, -1.0};
    double dp_min = 0.0, dp_max = 0.0;
    AxisProfile p_min, p_max;
    ASSERT_TRUE(compute_displacement_bounds(s0, sf, lim, 0.8, dp_min, dp_max, &p_min, &p_max));
    EXPECT_LT(dp_min, dp_max);
    EXPECT_NEAR(p_min.qf - s0.q, dp_min, 1e-5);
    EXPECT_NEAR(p_max.qf - s0.q, dp_max, 1e-5);
    AxisLimits unc_lim = lim;
    unc_lim.q_min = -std::numeric_limits<double>::infinity();
    unc_lim.q_max = std::numeric_limits<double>::infinity();
    verify_axis_profile_strict(p_min, s0, {s0.q + dp_min, sf.v, sf.a}, unc_lim);
    verify_axis_profile_strict(p_max, s0, {s0.q + dp_max, sf.v, sf.a}, unc_lim);
  }

  // E) 1-DOF velocity control primitives: min-time optimality & stretched duration.
  {
    const AxisState s0{0.2, 1.4, -3.0};
    AxisProfile p_vel;
    AxisLimits unc_lim = lim;
    unc_lim.q_min = -std::numeric_limits<double>::infinity();
    unc_lim.q_max = std::numeric_limits<double>::infinity();
    ASSERT_TRUE(solve_axis_velocity_min_time(s0, -1.8, 2.0, unc_lim, p_vel));
    verify_axis_profile_strict(p_vel, s0, {0.0, -1.8, 2.0}, unc_lim, false);

    // Strictly shorter than T_min must fail.
    AxisProfile too_fast;
    EXPECT_FALSE(solve_axis_velocity_at_duration(s0, -1.8, 2.0, unc_lim, p_vel.duration - 2e-3, too_fast));

    // Stretched duration must succeed at exact target duration.
    AxisProfile p_stretch;
    const double T_s = p_vel.duration * 1.5 + 0.05;
    ASSERT_TRUE(solve_axis_velocity_at_duration(s0, -1.8, 2.0, unc_lim, T_s, p_stretch));
    EXPECT_NEAR(p_stretch.duration, T_s, 1e-6);
    verify_axis_profile_strict(p_stretch, s0, {0.0, -1.8, 2.0}, unc_lim, false);
  }
}

// ---------------------------------------------------------------------------
// 3. Native 3rd-Order OTG: Randomized Asymmetric Stress, Time-Optimality,
//    Physical Blocked Intervals, Real Bounded-Position Clamping & Two-Sided Corridor
// ---------------------------------------------------------------------------
TEST(OtgScurvePvaTest, NativeThirdOrderOtgRandomizedAsymmetricBoundedAndBlockedIntervals)
{
  std::mt19937_64 rng(77777ULL);

  // A) 200 unconstrained asymmetric state-to-state cases + optimality & Step 2 synchronization.
  for (int tc = 0; tc < 200; ++tc) {
    AxisLimits lim;
    lim.v_max = std::uniform_real_distribution<double>(1.0, 4.0)(rng);
    lim.v_min = -std::uniform_real_distribution<double>(1.0, 4.0)(rng);
    lim.a_max = std::uniform_real_distribution<double>(3.0, 15.0)(rng);
    lim.a_min = -std::uniform_real_distribution<double>(3.0, 15.0)(rng);
    lim.j_max = std::uniform_real_distribution<double>(30.0, 200.0)(rng);

    AxisState s0{
      std::uniform_real_distribution<double>(-2.0, 2.0)(rng),
      std::uniform_real_distribution<double>(0.8 * lim.v_min, 0.8 * lim.v_max)(rng),
      std::uniform_real_distribution<double>(0.8 * lim.a_min, 0.8 * lim.a_max)(rng)
    };
    AxisState sf{
      std::uniform_real_distribution<double>(-2.0, 2.0)(rng),
      std::uniform_real_distribution<double>(0.8 * lim.v_min, 0.8 * lim.v_max)(rng),
      std::uniform_real_distribution<double>(0.8 * lim.a_min, 0.8 * lim.a_max)(rng)
    };
    project_state_feasible(s0.q, s0.v, s0.a, lim, 0.95);
    project_state_feasible(sf.q, sf.v, sf.a, lim, 0.95);

    const Step1Result r1 = solve_axis_unconstrained_step1(s0, sf, lim);
    ASSERT_TRUE(r1.ok) << "Unconstrained Step 1 failed at tc=" << tc;
    verify_axis_profile_strict(r1.min_profile, s0, sf, lim);

    // Time-optimality check: strictly below t_min must be infeasible.
    if (r1.t_min > 0.01) {
      AxisProfile p_sub;
      EXPECT_FALSE(solve_axis_unconstrained_step2(s0, sf, lim, r1.t_min - 2e-3, p_sub))
        << "Step 2 unexpectedly succeeded below t_min at tc=" << tc;
    }

    // Step 2 at a stretched duration T > t_min (outside blocked intervals).
    double T_stretch = r1.t_min * 1.35 + 0.05;
    for (const auto & blk : r1.blocked_intervals) {
      if (T_stretch >= blk.first - 1e-3 && T_stretch <= blk.second + 1e-3) {
        T_stretch = blk.second + 0.05;
      }
    }
    AxisProfile p2;
    ASSERT_TRUE(solve_axis_unconstrained_step2(s0, sf, lim, T_stretch, p2)) << "Step 2 failed at tc=" << tc;
    EXPECT_NEAR(p2.duration, T_stretch, 1e-6);
    verify_axis_profile_strict(p2, s0, sf, lim);
  }

  // B) Physical blocked-interval test: s0 == sf with nonzero (v, a) has t_min = 0 and a physical
  //    blocked interval (0, t_loop) before a round-trip loop can return to (q0, v0, a0).
  {
    AxisLimits lim;
    lim.v_min = -3.0; lim.v_max = 3.0;
    lim.a_min = -8.0; lim.a_max = 8.0;
    lim.j_max = 60.0;
    const AxisState loop_st{0.0, 1.5, 0.0};
    const Step1Result r_loop = solve_axis_unconstrained_step1(loop_st, loop_st, lim);
    ASSERT_TRUE(r_loop.ok);
    EXPECT_NEAR(r_loop.t_min, 0.0, 1e-9);
    ASSERT_FALSE(r_loop.blocked_intervals.empty());
    const auto [b_lo, b_hi] = r_loop.blocked_intervals.front();
    ASSERT_GT(b_hi - b_lo, 0.05);

    AxisProfile p_mid;
    EXPECT_FALSE(solve_axis_unconstrained_step2(loop_st, loop_st, lim, 0.5 * (b_lo + b_hi), p_mid));
    AxisProfile p_after;
    ASSERT_TRUE(solve_axis_unconstrained_step2(loop_st, loop_st, lim, b_hi + 0.02, p_after));
    verify_axis_profile_strict(p_after, loop_st, loop_st, lim);
  }

  // C) 150 hard-position-bounded randomized cases.
  int clamped_cases = 0;
  for (int tc = 0; tc < 150; ++tc) {
    AxisLimits lim{-1.0, 1.0, -3.0, 3.0, -10.0, 10.0, 120.0};
    AxisState s0{
      std::uniform_real_distribution<double>(-0.92, 0.92)(rng),
      std::uniform_real_distribution<double>(-2.2, 2.2)(rng),
      std::uniform_real_distribution<double>(-6.0, 6.0)(rng)
    };
    AxisState sf{
      std::uniform_real_distribution<double>(-0.92, 0.92)(rng),
      std::uniform_real_distribution<double>(-2.2, 2.2)(rng),
      std::uniform_real_distribution<double>(-6.0, 6.0)(rng)
    };
    project_state_feasible(s0.q, s0.v, s0.a, lim, 0.90);
    project_state_feasible(sf.q, sf.v, sf.a, lim, 0.90);
    ASSERT_TRUE(validate_axis_state(s0, lim, true, false));
    ASSERT_TRUE(validate_axis_state(sf, lim, false, true));

    AxisProfile prof;
    bool clamped = false;
    SolveStatus status = SolveStatus::INFEASIBLE;
    const bool ok = solve_axis_bounded_min_time(s0, sf, lim, prof, &clamped, 0, &status);
    ASSERT_TRUE(ok) << "Bounded min-time failed at tc=" << tc << " status=" << static_cast<int>(status);
    EXPECT_EQ(status, SolveStatus::OK);
    if (clamped) {
      ++clamped_cases;
    }
    verify_axis_profile_strict(prof, s0, sf, lim);
  }

  // D) Explicit wall-grazing cases verifying bounded clamping without silent failure swallowing.
  {
    AxisLimits base_lim;
    base_lim.v_min = -3.0; base_lim.v_max = 3.0;
    base_lim.a_min = -8.0; base_lim.a_max = 8.0;
    base_lim.j_max = 30.0;
    int eligible = 0;
    int succeeded = 0;
    for (int trial = 0; trial < 1000 && clamped_cases < 15; ++trial) {
      AxisState s0{
        std::uniform_real_distribution<double>(-0.3, 0.3)(rng),
        std::uniform_real_distribution<double>(-2.5, 2.5)(rng),
        std::uniform_real_distribution<double>(-7.0, 7.0)(rng)
      };
      AxisState sf{
        std::uniform_real_distribution<double>(-0.3, 0.3)(rng),
        std::uniform_real_distribution<double>(-2.5, 2.5)(rng),
        std::uniform_real_distribution<double>(-7.0, 7.0)(rng)
      };
      if (!validate_axis_state(s0, base_lim, true, false) ||
          !validate_axis_state(sf, base_lim, false, true))
      {
        continue;
      }
      const Step1Result unc = solve_axis_unconstrained_step1(s0, sf, base_lim);
      if (!unc.ok) {
        continue;
      }
      AxisLimits tight = base_lim;
      tight.q_min = -5.0;
      tight.q_max = unc.min_profile.extrema.max - 0.002;
      if (validate_axis_state(s0, tight, true, false) &&
          validate_axis_state(sf, tight, false, true))
      {
        ++eligible;
        AxisProfile prof;
        bool clamped = false;
        SolveStatus st = SolveStatus::INFEASIBLE;
        if (solve_axis_bounded_min_time(s0, sf, tight, prof, &clamped, 0, &st)) {
          ++succeeded;
          EXPECT_EQ(st, SolveStatus::OK);
          EXPECT_TRUE(clamped);
          if (clamped) {
            ++clamped_cases;
          }
          verify_axis_profile_strict(prof, s0, sf, tight);
        }
        continue;
      }
      tight.q_min = unc.min_profile.extrema.min + 0.002;
      tight.q_max = 5.0;
      if (validate_axis_state(s0, tight, true, false) &&
          validate_axis_state(sf, tight, false, true))
      {
        ++eligible;
        AxisProfile prof;
        bool clamped = false;
        SolveStatus st = SolveStatus::INFEASIBLE;
        if (solve_axis_bounded_min_time(s0, sf, tight, prof, &clamped, 0, &st)) {
          ++succeeded;
          EXPECT_EQ(st, SolveStatus::OK);
          EXPECT_TRUE(clamped);
          if (clamped) {
            ++clamped_cases;
          }
          verify_axis_profile_strict(prof, s0, sf, tight);
        }
      }
    }
    ASSERT_GT(eligible, 0);
    EXPECT_GE(succeeded * 10, eligible * 9)
      << "Too many eligible wall-grazing cases failed: " << succeeded << "/" << eligible;
  }
  EXPECT_GE(clamped_cases, 10);

  // E) Genuine bounded fixed-duration test where unconstrained Step 2 ACTUALLY breaches q_max,
  //    proving solve_axis_bounded_at_duration executes its boundary-arc / bounce solver!
  {
    const AxisLimits rail_lim{-0.5, 0.5, -3.0, 3.0, -8.0, 8.0, 40.0};
    AxisLimits unc_lim = rail_lim;
    unc_lim.q_min = -std::numeric_limits<double>::infinity();
    unc_lim.q_max = std::numeric_limits<double>::infinity();

    // Moving towards upper wall q_max = 0.50 and exiting away from it; both states brake-feasible
    // (min_upper_excursion(0.25, 1.3, 0, -8, 40) ~ 0.472 < 0.50).
    const AxisState r_s0{0.25, 1.3, 0.0};
    const AxisState r_sf{0.25, -1.3, 0.0};
    ASSERT_TRUE(validate_axis_state(r_s0, rail_lim, true, false));
    ASSERT_TRUE(validate_axis_state(r_sf, rail_lim, false, true));

    const Step1Result unc1 = solve_axis_unconstrained_step1(r_s0, r_sf, unc_lim);
    ASSERT_TRUE(unc1.ok);
    // Find a stretched duration where unconstrained Step 2 violates q_max = 0.50.
    double T_breach = 0.0;
    for (const double cand : {unc1.t_min * 1.15, unc1.t_min * 1.30, unc1.t_min * 1.50, unc1.t_min * 1.80}) {
      AxisProfile p_unc;
      if (solve_axis_unconstrained_step2(r_s0, r_sf, unc_lim, cand, p_unc) &&
          p_unc.extrema.max > rail_lim.q_max + 1e-4)
      {
        T_breach = cand;
        break;
      }
    }
    ASSERT_GT(T_breach, 0.0) << "Test setup failed to induce unconstrained Step 2 wall breach";

    AxisProfile r_prof;
    double next_T = 0.0;
    SolveStatus r_st = SolveStatus::INFEASIBLE;
    ASSERT_TRUE(solve_axis_bounded_at_duration(r_s0, r_sf, rail_lim, T_breach, r_prof, next_T, 0, &r_st));
    EXPECT_EQ(r_st, SolveStatus::OK);
    EXPECT_NEAR(r_prof.duration, T_breach, 1e-6);
    verify_axis_profile_strict(r_prof, r_s0, r_sf, rail_lim);
  }

  // F) Two-sided narrow corridor test: both upper and lower walls constrain motion.
  {
    const AxisLimits corr_lim{-0.25, 0.25, -3.0, 3.0, -8.0, 8.0, 60.0};
    const AxisState c_s0{0.10, 1.0, 0.0};
    const AxisState c_sf{-0.10, -1.0, 0.0};
    ASSERT_TRUE(validate_axis_state(c_s0, corr_lim, true, false));
    ASSERT_TRUE(validate_axis_state(c_sf, corr_lim, false, true));
    AxisProfile c_prof;
    SolveStatus c_st = SolveStatus::INFEASIBLE;
    ASSERT_TRUE(solve_axis_bounded_min_time(c_s0, c_sf, corr_lim, c_prof, nullptr, 0, &c_st));
    EXPECT_EQ(c_st, SolveStatus::OK);
    verify_axis_profile_strict(c_prof, c_s0, c_sf, corr_lim);
  }

  // G) Infeasible braking-violation state must be rejected cleanly with INFEASIBLE.
  AxisLimits tight_lim{-0.5, 0.5, -3.0, 3.0, -8.0, 8.0, 100.0};
  AxisState doomed_start{0.49, 2.5, 5.0};
  EXPECT_FALSE(validate_axis_state(doomed_start, tight_lim, true, false));
  AxisProfile bad_prof;
  SolveStatus bad_status = SolveStatus::OK;
  EXPECT_FALSE(solve_axis_bounded_min_time(doomed_start, {0.0, 0.0, 0.0}, tight_lim, bad_prof, nullptr, 0, &bad_status));
  EXPECT_EQ(bad_status, SolveStatus::INFEASIBLE);
}

// ---------------------------------------------------------------------------
// 4. Synchronized 6-DOF MultiDoF OTG: All Synchronization / Discretization /
//    Duration Modes, Velocity Mode & Error Handling
// ---------------------------------------------------------------------------
TEST(OtgScurvePvaTest, MultiDofAllSynchronizationAndDurationModes)
{
  MultiDoFInput inp;
  inp.control_interface = ControlInterface::POSITION;
  inp.synchronization = Synchronization::TIME;
  inp.discretization = DurationDiscretization::DISCRETE;
  inp.dt_step = 0.001;
  for (int i = 0; i < 6; ++i) {
    inp.limits.push_back({-2.5, 2.5, -3.14, 3.14, -8.0, 8.0, 150.0});
    inp.current.push_back({-0.4 * (i - 2), 0.5 * ((i % 2) ? 1.0 : -1.0), 0.8});
    inp.target.push_back({0.5 * (i - 2), -0.3 * ((i % 2) ? 1.0 : -1.0), -0.5});
  }

  // A) POSITION + TIME + DISCRETE (1 ms ticks).
  const MultiDoFResult res = solve_multidof(inp);
  ASSERT_TRUE(res.ok);
  ASSERT_EQ(res.profiles.size(), 6u);
  EXPECT_NEAR(res.duration * 1000.0, std::round(res.duration * 1000.0), 1e-9);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(res.profiles[i].duration, res.duration, 1e-6);
    verify_axis_profile_strict(res.profiles[i], inp.current[i], inp.target[i], inp.limits[i]);
  }

  // B) POSITION + TIME + CONTINUOUS + exact_duration.
  {
    MultiDoFInput ex = inp;
    ex.discretization = DurationDiscretization::CONTINUOUS;
    ex.exact_duration = res.duration + 0.2345;
    const MultiDoFResult ex_res = solve_multidof(ex);
    ASSERT_TRUE(ex_res.ok);
    EXPECT_NEAR(ex_res.duration, *ex.exact_duration, 1e-6);
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_NEAR(ex_res.profiles[i].duration, *ex.exact_duration, 1e-6);
      verify_axis_profile_strict(ex_res.profiles[i], ex.current[i], ex.target[i], ex.limits[i]);
    }
  }

  // C) POSITION + minimum_duration.
  {
    MultiDoFInput md = inp;
    md.minimum_duration = res.duration + 0.30;
    const MultiDoFResult md_res = solve_multidof(md);
    ASSERT_TRUE(md_res.ok);
    EXPECT_GE(md_res.duration, *md.minimum_duration - 1e-6);
    for (size_t i = 0; i < 6; ++i) {
      verify_axis_profile_strict(md_res.profiles[i], md.current[i], md.target[i], md.limits[i]);
    }
  }

  // D) Synchronization::PHASE for rest-to-rest collinear motion.
  {
    MultiDoFInput ph;
    ph.control_interface = ControlInterface::POSITION;
    ph.synchronization = Synchronization::PHASE;
    ph.discretization = DurationDiscretization::CONTINUOUS;
    for (int i = 0; i < 6; ++i) {
      ph.limits.push_back({-3.0, 3.0, -3.0, 3.0, -8.0, 8.0, 120.0});
      ph.current.push_back({0.0, 0.0, 0.0});
      ph.target.push_back({0.2 * (i + 1), 0.0, 0.0});
    }
    const MultiDoFResult ph_res = solve_multidof(ph);
    ASSERT_TRUE(ph_res.ok);
    ASSERT_EQ(ph_res.profiles.size(), 6u);
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_NEAR(ph_res.profiles[i].duration, ph_res.duration, 1e-6);
      verify_axis_profile_strict(ph_res.profiles[i], ph.current[i], ph.target[i], ph.limits[i]);
    }
    // At midpoint t = duration / 2, all axes are at the exact same progress fraction (0.5).
    const double t_mid = 0.5 * ph_res.duration;
    double q0 = 0.0, v0 = 0.0, a0 = 0.0, j0 = 0.0;
    ph_res.profiles[0].eval(t_mid, q0, v0, a0, j0);
    const double frac0 = q0 / ph.target[0].q;
    for (size_t i = 1; i < 6; ++i) {
      double qi = 0.0, vi = 0.0, ai = 0.0, ji = 0.0;
      ph_res.profiles[i].eval(t_mid, qi, vi, ai, ji);
      EXPECT_NEAR(qi / ph.target[i].q, frac0, 1e-4) << "axis " << i;
    }
  }

  // E) Synchronization::NONE: each axis finishes at its own independent minimum duration.
  {
    MultiDoFInput none_inp = inp;
    none_inp.synchronization = Synchronization::NONE;
    none_inp.discretization = DurationDiscretization::CONTINUOUS;
    const MultiDoFResult none_res = solve_multidof(none_inp);
    ASSERT_TRUE(none_res.ok);
    ASSERT_EQ(none_res.independent_min_durations.size(), 6u);
    double max_indep = 0.0;
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_NEAR(none_res.profiles[i].duration, none_res.independent_min_durations[i], 1e-6);
      max_indep = std::max(max_indep, none_res.independent_min_durations[i]);
      verify_axis_profile_strict(none_res.profiles[i], none_inp.current[i], none_inp.target[i], none_inp.limits[i]);
    }
    EXPECT_NEAR(none_res.duration, max_indep, 1e-6);
  }

  // F) VELOCITY + TIME + DISCRETE: all axes synchronized to shared duration.
  {
    MultiDoFInput vel_inp = inp;
    vel_inp.control_interface = ControlInterface::VELOCITY;
    const MultiDoFResult vel_res = solve_multidof(vel_inp);
    ASSERT_TRUE(vel_res.ok);
    EXPECT_NEAR(vel_res.duration * 1000.0, std::round(vel_res.duration * 1000.0), 1e-9);
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_NEAR(vel_res.profiles[i].duration, vel_res.duration, 1e-6);
      verify_axis_profile_strict(vel_res.profiles[i], vel_inp.current[i], vel_inp.target[i], vel_inp.limits[i], false);
    }
  }

  // G) Edge cases: all_zero stationary, max_duration exceeded, empty/mismatched inputs.
  {
    MultiDoFInput zero_inp;
    for (int i = 0; i < 6; ++i) {
      zero_inp.limits.push_back({-2.0, 2.0, -3.0, 3.0, -8.0, 8.0, 100.0});
      zero_inp.current.push_back({0.1 * i, 0.0, 0.0});
      zero_inp.target.push_back({0.1 * i, 0.0, 0.0});
    }
    const MultiDoFResult z_res = solve_multidof(zero_inp);
    ASSERT_TRUE(z_res.ok);
    EXPECT_DOUBLE_EQ(z_res.duration, 0.0);

    MultiDoFInput short_cap = inp;
    short_cap.max_duration = 0.01;
    EXPECT_FALSE(solve_multidof(short_cap).ok);

    MultiDoFInput bad_size = inp;
    bad_size.target.pop_back();
    EXPECT_FALSE(solve_multidof(bad_size).ok);

    MultiDoFInput empty_inp;
    EXPECT_FALSE(solve_multidof(empty_inp).ok);
  }
}

TEST(OtgScurvePvaTest, VelocityNoneHonorsExactMinimumMaximumAndInvalidDurations)
{
  MultiDoFInput input;
  input.control_interface = ControlInterface::VELOCITY;
  input.synchronization = Synchronization::NONE;
  input.current = {{0.0, 0.8, 0.0}, {0.0, -0.3, 0.2}};
  input.target = {{0.0, 0.0, 0.0}, {0.0, 0.2, 0.0}};
  input.limits.assign(2, {-10.0, 10.0, -3.0, 3.0, -8.0, 8.0, 100.0});
  const auto independent = solve_multidof(input);
  ASSERT_TRUE(independent.ok);
  input.exact_duration = independent.duration + 0.5;
  const auto exact = solve_multidof(input);
  ASSERT_TRUE(exact.ok);
  EXPECT_NEAR(exact.duration, *input.exact_duration, 1e-8);
  for (size_t j = 0; j < input.current.size(); ++j) {
    EXPECT_NEAR(exact.profiles[j].duration, *input.exact_duration, 1e-8);
    verify_axis_profile_strict(exact.profiles[j], input.current[j], input.target[j], input.limits[j], false);
  }
  input.exact_duration = independent.duration * 0.5;
  EXPECT_FALSE(solve_multidof(input).ok);
  input.exact_duration.reset();
  input.max_duration = independent.duration * 0.5;
  EXPECT_FALSE(solve_multidof(input).ok);
  input.max_duration = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(solve_multidof(input).ok);  // An unbounded upper duration remains supported.
  input.max_duration = 10.0;
  input.minimum_duration = independent.duration + 0.3;
  const auto minimum = solve_multidof(input);
  ASSERT_TRUE(minimum.ok);
  for (const auto & p : minimum.profiles) {
    EXPECT_GE(p.duration, *input.minimum_duration - 1e-8);
  }
  input.exact_duration = *input.minimum_duration - 0.1;
  EXPECT_FALSE(solve_multidof(input).ok);
  for (double invalid : {-0.1, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()}) {
    input.minimum_duration.reset();
    input.exact_duration = invalid;
    EXPECT_FALSE(solve_multidof(input).ok);
    input.exact_duration.reset();
    input.minimum_duration = invalid;
    EXPECT_FALSE(solve_multidof(input).ok);
  }
}

constexpr double kInf = std::numeric_limits<double>::infinity();

// Two rest-to-rest collinear axes with different limits (the audit reproduction input).
MultiDoFInput two_axis_rest_to_rest()
{
  MultiDoFInput in;
  in.current = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
  in.target = {{1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
  in.limits = {{-kInf, kInf, -2.0, 2.0, -3.0, 3.0, 10.0}, {-kInf, kInf, -1.0, 1.0, -2.0, 2.0, 3.0}};
  return in;
}

bool on_duration_grid(double t, double dt)
{
  const double steps = std::round(t / dt);
  return steps >= 1.0 && std::abs(t - steps * dt) <= 1e-9;
}

// The documented contract every successful result must honor.
void expect_duration_contract(const MultiDoFInput & in, const MultiDoFResult & r)
{
  ASSERT_TRUE(r.ok);
  ASSERT_EQ(r.profiles.size(), in.current.size());
  const bool discrete = in.discretization == DurationDiscretization::DISCRETE;
  EXPECT_LE(r.duration, in.max_duration + 1e-9);
  if (in.minimum_duration) {
    EXPECT_GE(r.duration, *in.minimum_duration - 1e-9);
  }
  if (in.exact_duration) {
    EXPECT_NEAR(r.duration, *in.exact_duration, 1e-9);
  }
  if (discrete) {
    EXPECT_TRUE(on_duration_grid(r.duration, in.dt_step)) << r.duration;
  }
  const bool independent = r.synchronization == Synchronization::NONE && !in.exact_duration;
  double longest = 0.0;
  for (size_t i = 0; i < r.profiles.size(); ++i) {
    const auto & p = r.profiles[i];
    longest = std::max(longest, p.duration);
    if (independent) {
      if (in.minimum_duration) {
        EXPECT_GE(p.duration, *in.minimum_duration - 1e-6) << "axis " << i;
      }
      if (discrete) {
        EXPECT_TRUE(on_duration_grid(p.duration, in.dt_step)) << "axis " << i << " " << p.duration;
      }
    } else {
      EXPECT_NEAR(p.duration, r.duration, 1e-6) << "axis " << i;
    }
    const bool velocity = in.control_interface == ControlInterface::VELOCITY;
    verify_axis_profile_strict(p, in.current[i], in.target[i], in.limits[i], !velocity);
  }
  if (independent) {
    EXPECT_NEAR(longest, r.duration, 1e-6);
  }
}

// Largest deviation from one shared normalized profile, sampled over the whole trajectory:
// q_i - q0_i = dq_i * s(t) (POSITION) or v_i - v0_i = dv_i * s(t) with matching
// accelerations (VELOCITY).
double phase_drift(const MultiDoFInput & in, const MultiDoFResult & r)
{
  const bool velocity = in.control_interface == ControlInterface::VELOCITY;
  auto delta = [&](size_t i) {
    return velocity ? in.target[i].v - in.current[i].v : in.target[i].q - in.current[i].q;
  };
  size_t lead = 0;
  for (size_t i = 1; i < in.current.size(); ++i) {
    if (std::abs(delta(i)) > std::abs(delta(lead))) {
      lead = i;
    }
  }
  double worst = 0.0;
  for (int k = 0; k <= 2000; ++k) {
    const double t = r.duration * k / 2000.0;
    double q = 0.0, v = 0.0, a = 0.0, j = 0.0;
    r.profiles[lead].eval(t, q, v, a, j);
    const double s = velocity ? (v - in.current[lead].v) / delta(lead) :
      (q - in.current[lead].q) / delta(lead);
    const double s_rate = (velocity ? a : v) / delta(lead);
    for (size_t i = 0; i < in.current.size(); ++i) {
      r.profiles[i].eval(t, q, v, a, j);
      const double value = velocity ? v - in.current[i].v : q - in.current[i].q;
      const double rate = velocity ? a : v;
      worst = std::max(worst, std::abs(value - delta(i) * s));
      worst = std::max(worst, std::abs(rate - delta(i) * s_rate));
    }
  }
  return worst;
}

// ---------------------------------------------------------------------------
// 4b. Duration Contract on Every Success Path: POSITION + NONE, PHASE Bounds,
//     Stationary Trajectories, Quantized Durations & Invalid DISCRETE Steps
// ---------------------------------------------------------------------------
TEST(OtgScurvePvaTest, DurationContractHoldsForNonePhaseStationaryAndDiscreteResults)
{
  // A) POSITION + NONE keeps independent axis timing within the bounds.
  {
    MultiDoFInput in = two_axis_rest_to_rest();
    in.synchronization = Synchronization::NONE;
    const auto free = solve_multidof(in);
    expect_duration_contract(in, free);
    EXPECT_EQ(free.synchronization, Synchronization::NONE);
    ASSERT_LT(free.independent_min_durations[0], free.independent_min_durations[1] - 0.5);
    EXPECT_NEAR(free.profiles[0].duration, free.independent_min_durations[0], 1e-9);
    EXPECT_NEAR(free.profiles[1].duration, free.independent_min_durations[1], 1e-9);

    in.max_duration = 0.1;
    const auto capped = solve_multidof(in);
    EXPECT_FALSE(capped.ok);
    EXPECT_EQ(capped.status, SolveStatus::INFEASIBLE);
    in.max_duration = free.duration;  // the longest axis exactly fits
    expect_duration_contract(in, solve_multidof(in));
    in.max_duration = 120.0;

    in.minimum_duration = 10.0;
    const auto floored = solve_multidof(in);
    expect_duration_contract(in, floored);
    EXPECT_EQ(floored.synchronization, Synchronization::NONE);
    in.minimum_duration = 0.5 * (free.independent_min_durations[0] + free.independent_min_durations[1]);
    const auto between = solve_multidof(in);
    expect_duration_contract(in, between);
    EXPECT_NEAR(between.profiles[0].duration, *in.minimum_duration, 1e-9);  // raised to the floor
    EXPECT_NEAR(between.profiles[1].duration, free.independent_min_durations[1], 1e-9);  // own time
    in.minimum_duration.reset();

    in.discretization = DurationDiscretization::DISCRETE;
    in.dt_step = 0.1;
    const auto quantized = solve_multidof(in);
    expect_duration_contract(in, quantized);
    EXPECT_NEAR(quantized.profiles[0].duration, 1.5, 1e-9);  // ceil(1.493 / 0.1) steps
    EXPECT_NEAR(quantized.profiles[1].duration, 3.2, 1e-9);  // ceil(3.155 / 0.1) steps
    in.max_duration = 3.15;  // below the quantized longest axis
    EXPECT_FALSE(solve_multidof(in).ok);
  }

  // B) POSITION + PHASE: the free-duration branch honors max_duration and quantization.
  {
    MultiDoFInput in = two_axis_rest_to_rest();
    in.synchronization = Synchronization::PHASE;
    const auto phase = solve_multidof(in);
    expect_duration_contract(in, phase);
    EXPECT_EQ(phase.synchronization, Synchronization::PHASE);
    in.max_duration = 0.1;
    EXPECT_FALSE(solve_multidof(in).ok);
    in.max_duration = 120.0;
    in.discretization = DurationDiscretization::DISCRETE;
    in.dt_step = 0.25;
    const auto grid = solve_multidof(in);
    expect_duration_contract(in, grid);
    EXPECT_EQ(grid.synchronization, Synchronization::PHASE);
    EXPECT_LT(phase_drift(in, grid), 1e-6);
  }

  // C) Stationary trajectories: one step when DISCRETE, never above max_duration.
  {
    MultiDoFInput in;
    in.current = {{0.1, 0.0, 0.0}, {-0.2, 0.0, 0.0}};
    in.target = in.current;
    in.limits.assign(2, AxisLimits{});
    for (const auto sync : {Synchronization::TIME, Synchronization::PHASE, Synchronization::NONE}) {
      in.synchronization = sync;
      in.discretization = DurationDiscretization::CONTINUOUS;
      in.max_duration = 120.0;
      const auto r = solve_multidof(in);
      expect_duration_contract(in, r);
      EXPECT_DOUBLE_EQ(r.duration, 0.0);
      in.discretization = DurationDiscretization::DISCRETE;
      in.dt_step = 0.1;
      const auto step = solve_multidof(in);
      expect_duration_contract(in, step);
      EXPECT_NEAR(step.duration, 0.1, 1e-12);
      in.max_duration = 0.01;  // below the single admissible step
      const auto too_short = solve_multidof(in);
      EXPECT_FALSE(too_short.ok);
      EXPECT_NEAR(too_short.next_feasible_duration, 0.1, 1e-12);
      in.max_duration = 120.0;
      in.minimum_duration = 0.33;
      const auto dwell = solve_multidof(in);
      expect_duration_contract(in, dwell);
      EXPECT_NEAR(dwell.duration, 0.4, 1e-9);
      in.minimum_duration.reset();
    }
  }

  // D) DISCRETE requires a finite positive step, in every mode and interface.
  for (const auto iface : {ControlInterface::POSITION, ControlInterface::VELOCITY}) {
    for (const auto sync : {Synchronization::TIME, Synchronization::PHASE, Synchronization::NONE}) {
      for (const bool stationary : {true, false}) {
        MultiDoFInput in = two_axis_rest_to_rest();
        in.control_interface = iface;
        in.synchronization = sync;
        in.discretization = DurationDiscretization::DISCRETE;
        if (stationary) {
          in.target = in.current;
        } else if (iface == ControlInterface::VELOCITY) {
          in.target = {{0.0, 0.4, 0.0}, {0.0, 0.8, 0.0}};
        }
        for (const double dt : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(), kInf, -kInf}) {
          in.dt_step = dt;
          EXPECT_FALSE(solve_multidof(in).ok) << "dt=" << dt;
        }
        in.dt_step = 0.01;
        expect_duration_contract(in, solve_multidof(in));
        // An exact duration must lie on the step grid.
        const auto base = solve_multidof(in);
        in.exact_duration = base.duration + 0.105;
        EXPECT_FALSE(solve_multidof(in).ok);
        in.exact_duration = base.duration + 0.11;
        expect_duration_contract(in, solve_multidof(in));
      }
    }
  }
}

// ---------------------------------------------------------------------------
// 4c. PHASE Keeps One Shared Normalized Profile Whenever Feasible (Exact Duration and
//     Velocity Interface), Reports the TIME Fallback Otherwise
// ---------------------------------------------------------------------------
TEST(OtgScurvePvaTest, PhaseSynchronizationExactDurationAndVelocityProportionality)
{
  // A) POSITION + PHASE + exact duration preserves the straight joint-space line.
  {
    MultiDoFInput in = two_axis_rest_to_rest();
    in.synchronization = Synchronization::PHASE;
    const auto free = solve_multidof(in);
    ASSERT_TRUE(free.ok);
    for (const double extra : {0.0, 0.5, 2.0}) {
      in.exact_duration = free.duration + extra;
      const auto exact = solve_multidof(in);
      expect_duration_contract(in, exact);
      EXPECT_EQ(exact.synchronization, Synchronization::PHASE) << extra;
      EXPECT_LT(phase_drift(in, exact), 1e-6) << extra;
    }
    // Proportional nonzero endpoint derivatives remain phase-compatible.
    in.current = {{0.0, 0.2, 0.4}, {0.0, 0.4, 0.8}};
    in.target = {{1.0, -0.1, 0.2}, {2.0, -0.2, 0.4}};
    in.exact_duration.reset();
    const auto moving = solve_multidof(in);
    expect_duration_contract(in, moving);
    EXPECT_EQ(moving.synchronization, Synchronization::PHASE);
    in.exact_duration = moving.duration + 0.75;
    const auto moving_exact = solve_multidof(in);
    expect_duration_contract(in, moving_exact);
    EXPECT_EQ(moving_exact.synchronization, Synchronization::PHASE);
    EXPECT_LT(phase_drift(in, moving_exact), 1e-6);
    // A non-collinear target cannot share one profile: the documented TIME fallback is reported.
    in = two_axis_rest_to_rest();
    in.synchronization = Synchronization::PHASE;
    in.target[1].v = 0.3;
    in.exact_duration = free.duration + 0.5;
    const auto fallback = solve_multidof(in);
    expect_duration_contract(in, fallback);
    EXPECT_EQ(fallback.synchronization, Synchronization::TIME);
    // Shorter than the shared-profile minimum but feasible with independent shapes.
    in = two_axis_rest_to_rest();
    in.synchronization = Synchronization::PHASE;
    MultiDoFInput time_in = in;
    time_in.synchronization = Synchronization::TIME;
    const auto time_free = solve_multidof(time_in);
    ASSERT_TRUE(time_free.ok);
    if (time_free.duration < free.duration - 1e-3) {
      in.exact_duration = 0.5 * (time_free.duration + free.duration);
      const auto short_exact = solve_multidof(in);
      expect_duration_contract(in, short_exact);
      EXPECT_EQ(short_exact.synchronization, Synchronization::TIME);
    }
  }

  // B) VELOCITY + PHASE keeps velocity changes (and accelerations) proportional throughout.
  {
    MultiDoFInput in = two_axis_rest_to_rest();
    in.control_interface = ControlInterface::VELOCITY;
    in.synchronization = Synchronization::PHASE;
    in.target = {{0.0, 0.4, 0.0}, {0.0, 0.8, 0.0}};
    const auto phase = solve_multidof(in);
    expect_duration_contract(in, phase);
    EXPECT_EQ(phase.synchronization, Synchronization::PHASE);
    EXPECT_LT(phase_drift(in, phase), 1e-6);
    MultiDoFInput time_in = in;
    time_in.synchronization = Synchronization::TIME;
    const auto time = solve_multidof(time_in);
    ASSERT_TRUE(time.ok);
    EXPECT_GT(phase_drift(in, time), 1e-3);  // TIME does not share one profile here
    EXPECT_GE(phase.duration, time.duration - 1e-9);

    // Exact and minimum durations, nonzero proportional accelerations, opposite directions:
    // dv = (0.4, -0.8), a0 = 0.5 * dv, af = -0.25 * dv.
    in.current = {{0.0, 0.1, 0.2}, {0.0, 0.0, -0.4}};
    in.target = {{0.0, 0.5, -0.1}, {0.0, -0.8, 0.2}};
    const auto moving = solve_multidof(in);
    expect_duration_contract(in, moving);
    EXPECT_EQ(moving.synchronization, Synchronization::PHASE);
    EXPECT_LT(phase_drift(in, moving), 1e-6);
    in.exact_duration = moving.duration + 1.25;
    const auto exact = solve_multidof(in);
    expect_duration_contract(in, exact);
    EXPECT_EQ(exact.synchronization, Synchronization::PHASE);
    EXPECT_LT(phase_drift(in, exact), 1e-6);
    in.exact_duration.reset();
    in.minimum_duration = moving.duration + 0.4;
    in.discretization = DurationDiscretization::DISCRETE;
    in.dt_step = 0.001;
    const auto floored = solve_multidof(in);
    expect_duration_contract(in, floored);
    EXPECT_EQ(floored.synchronization, Synchronization::PHASE);
    EXPECT_LT(phase_drift(in, floored), 1e-6);

    // Endpoint accelerations that are not proportional to the velocity changes cannot share
    // one profile: the result reports TIME instead of claiming PHASE.
    in.minimum_duration.reset();
    in.discretization = DurationDiscretization::CONTINUOUS;
    in.target[1].a = 0.5;
    const auto fallback = solve_multidof(in);
    expect_duration_contract(in, fallback);
    EXPECT_EQ(fallback.synchronization, Synchronization::TIME);
    // No shared profile within max_duration, and TIME is not shorter here: rejected.
    in.target[1].a = 0.2;
    in.max_duration = 0.01;
    EXPECT_FALSE(solve_multidof(in).ok);
  }
}

// ---------------------------------------------------------------------------
// 4d. Fixed-Duration Velocity Transitions With Nonzero Initial and Final Acceleration
// ---------------------------------------------------------------------------
TEST(OtgScurvePvaTest, VelocityStretchWithNonzeroInitialAndFinalAcceleration)
{
  // A) Audit reproducer: (0, 0) -> (1, 0.5) stretched from the 1.3125 s minimum to 10 s.
  {
    AxisLimits lim{-kInf, kInf, -2.0, 2.0, -1.0, 1.0, 2.0};
    const AxisState s0{0.0, 0.0, 0.0};
    AxisProfile min_p;
    ASSERT_TRUE(solve_axis_velocity_min_time(s0, 1.0, 0.5, lim, min_p));
    EXPECT_NEAR(min_p.duration, 1.3125, 1e-9);
    AxisProfile p;
    ASSERT_TRUE(solve_axis_velocity_at_duration(s0, 1.0, 0.5, lim, 10.0, p));
    EXPECT_NEAR(p.duration, 10.0, 1e-9);
    verify_axis_profile_strict(p, s0, {0.0, 1.0, 0.5}, lim, false);
  }

  // B) Deterministic matrix of signs, including negative initial and final accelerations.
  {
    AxisLimits lim{-kInf, kInf, -2.0, 2.5, -1.5, 1.2, 3.0};
    int solved = 0;
    for (const double a0 : {-0.9, -0.4, 0.0, 0.5, 1.0}) {
      for (const double af : {-1.1, -0.3, 0.0, 0.6, 1.1}) {
        for (const double dv : {-1.2, -0.2, 0.0, 0.3, 1.4}) {
          const AxisState s0{0.0, 0.1, a0};
          const double vf = s0.v + dv;
          AxisProfile min_p;
          if (!solve_axis_velocity_min_time(s0, vf, af, lim, min_p)) {
            continue;
          }
          for (const double extra : {1e-3, 0.05, 0.7, 4.0, 25.0}) {
            const double T = min_p.duration + extra;
            // Starting or ending with acceleration a forces a velocity swing of a^2 / (2 j)
            // once the profile is long enough to bring a through zero.
            const double j = lim.j_max;
            const bool forced =
              (a0 > 0.0 && T >= a0 / j && s0.v + a0 * a0 / (2 * j) > lim.v_max) ||
              (a0 < 0.0 && T >= -a0 / j && s0.v - a0 * a0 / (2 * j) < lim.v_min) ||
              (af > 0.0 && T >= af / j && vf - af * af / (2 * j) < lim.v_min) ||
              (af < 0.0 && T >= -af / j && vf + af * af / (2 * j) > lim.v_max);
            AxisProfile p;
            const bool ok = solve_axis_velocity_at_duration(s0, vf, af, lim, T, p);
            if (forced) {
              EXPECT_FALSE(ok) << "a0=" << a0 << " af=" << af << " dv=" << dv << " T=" << T;
              continue;
            }
            // Reachable velocity changes form an interval bounded by the acceleration
            // envelopes (full-jerk ramps to the highest/lowest admissible plateau); a target
            // outside it is a genuine blocked duration.
            auto plateau_dv = [&](double a1) {
              const double r0 = std::abs(a1 - a0) / j;
              const double r2 = std::abs(af - a1) / j;
              return 0.5 * (a0 + a1) * r0 + a1 * (T - r0 - r2) + 0.5 * (a1 + af) * r2;
            };
            const double hi = plateau_dv(std::min(lim.a_max, 0.5 * (j * T + a0 + af)));
            const double lo = plateau_dv(std::max(lim.a_min, 0.5 * (a0 + af - j * T)));
            if (dv < lo - 1e-7 || dv > hi + 1e-7) {
              EXPECT_FALSE(ok);
              continue;
            }
            ASSERT_TRUE(ok) << "a0=" << a0 << " af=" << af << " dv=" << dv << " T=" << T;
            ++solved;
            EXPECT_NEAR(p.duration, T, 1e-9);
            verify_axis_profile_strict(p, s0, {0.0, vf, af}, lim, false);
          }
        }
      }
    }
    EXPECT_GT(solved, 400);

    // Starting near v_max while still accelerating: the minimum-time transition never brings
    // the acceleration through zero, but any 2 s profile must, overshooting v_max.
    const AxisLimits tight{-kInf, kInf, -2.0, 2.0, -1.5, 1.2, 3.0};
    const AxisState fast{0.0, 1.9, 1.0};
    AxisProfile fast_min, fast_long;
    ASSERT_TRUE(solve_axis_velocity_min_time(fast, 1.95, 1.0, tight, fast_min));
    EXPECT_FALSE(solve_axis_velocity_at_duration(fast, 1.95, 1.0, tight, 2.0, fast_long));
  }

  // C) Synchronized VELOCITY + TIME with nonzero target accelerations and a long minimum.
  {
    MultiDoFInput in;
    in.control_interface = ControlInterface::VELOCITY;
    in.current = {{0.0, 0.0, 0.0}, {0.0, 0.3, -0.2}, {0.0, -0.4, 0.3}};
    in.target = {{0.0, 1.0, 0.5}, {0.0, -0.5, -0.4}, {0.0, 0.2, 0.6}};
    in.limits.assign(3, {-kInf, kInf, -2.0, 2.0, -1.0, 1.0, 2.0});
    in.minimum_duration = 10.0;
    expect_duration_contract(in, solve_multidof(in));
    in.synchronization = Synchronization::NONE;
    expect_duration_contract(in, solve_multidof(in));
  }
}

// ---------------------------------------------------------------------------
// 5. JointPVASolver: Single-Segment API, Free-Duration Stage B2 Optimization,
//    Partial Pinning, Actual Sampled-Trajectory Waypoint Audit & Cancellation
// ---------------------------------------------------------------------------
TEST(OtgScurvePvaTest, JointPvaSingleSegmentFreeDurationPinnedAndCancellation)
{
  lite6_kinematics::KinematicsEngine engine;
  const auto kin = ament_index_cpp::get_package_share_directory("lite6_kinematics");
  ASSERT_TRUE(engine.load_limits(kin + "/config/kinematic_limits.yaml"));
  const auto & limits = engine.get_joint_limits();

  auto audit_pva_traj = [&](
    const SampledTrajectory1kHz & traj,
    double v_scale, double a_scale, double j_scale)
  {
    ASSERT_GE(traj.samples.size(), 2u);
    EXPECT_NEAR(traj.samples.front().time_sec, 0.0, 1e-9);
    EXPECT_NEAR(traj.samples.back().time_sec, traj.duration_sec, 1e-6);
    for (size_t k = 0; k < traj.samples.size(); ++k) {
      const auto & s = traj.samples[k];
      if (k > 0) {
        const double dt = s.time_sec - traj.samples[k - 1].time_sec;
        EXPECT_NEAR(dt, 0.001, 1e-6);
      }
      for (size_t j = 0; j < 6; ++j) {
        EXPECT_GE(s.q[j], limits[j].min_pos - 1e-5);
        EXPECT_LE(s.q[j], limits[j].max_pos + 1e-5);
        EXPECT_LE(std::abs(s.dq[j]), limits[j].max_vel * v_scale + 1e-3);
        EXPECT_LE(std::abs(s.ddq[j]), limits[j].max_acc * a_scale + 1e-2);
        if (k > 0) {
          const double dq_fd = (s.q[j] - traj.samples[k - 1].q[j]) / 0.001;
          const double dv_fd = (s.dq[j] - traj.samples[k - 1].dq[j]) / 0.001;
          const double jerk = std::abs(s.ddq[j] - traj.samples[k - 1].ddq[j]) / 0.001;
          EXPECT_NEAR(dq_fd, 0.5 * (s.dq[j] + traj.samples[k - 1].dq[j]), 5e-3);
          EXPECT_NEAR(dv_fd, 0.5 * (s.ddq[j] + traj.samples[k - 1].ddq[j]), 0.3);
          EXPECT_LE(jerk, limits[j].max_jerk * j_scale + 1.5);
        }
      }
    }
  };

  // A) JointPVASolver::solve_segment directly with non-zero boundary PVA and explicit_dt.
  {
    JointPVASolver::SegmentInput seg;
    seg.q0 = {0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
    seg.v0 = {0.3, -0.2, 0.2, 0.1, -0.1, 0.2};
    seg.a0 = {0.5, 0.0, -0.4, 0.2, 0.1, -0.3};
    seg.q1 = {0.4, 0.15, 1.3, 0.3, 0.45, -0.3};
    seg.v1 = {0.1, 0.1, -0.1, 0.0, 0.1, -0.1};
    seg.a1 = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    seg.explicit_dt = 0.85;

    SampledTrajectory1kHz seg_traj;
    std::string err_code, err_msg;
    ASSERT_TRUE(JointPVASolver::solve_segment(
      seg, limits, 0.8, 0.8, 0.9, {1, 1, 0, "seg"}, seg_traj, err_code, err_msg))
      << err_code << ": " << err_msg;
    EXPECT_NEAR(seg_traj.duration_sec, 0.85, 1e-6);
    audit_pva_traj(seg_traj, 0.8, 0.8, 0.9);
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_NEAR(seg_traj.samples.front().q[j], seg.q0[j], 1e-6);
      EXPECT_NEAR(seg_traj.samples.front().dq[j], seg.v0[j], 1e-6);
      EXPECT_NEAR(seg_traj.samples.back().q[j], seg.q1[j], 1e-5);
      EXPECT_NEAR(seg_traj.samples.back().dq[j], seg.v1[j], 1e-5);
    }

    // Impossibly short explicit_dt rejected cleanly.
    seg.explicit_dt = 0.005;
    EXPECT_FALSE(JointPVASolver::solve_segment(
      seg, limits, 0.8, 0.8, 0.9, {1, 1, 0, "seg_fast"}, seg_traj, err_code, err_msg));
    EXPECT_FALSE(err_code.empty());
  }

  // B) Multi-waypoint with NO explicit dt (pure free durations exercising Stage B2),
  //    plus partial pinning (v-pinned/a-free and a-pinned/v-free).
  const std::array<double, 6> start_q{0.0, 0.35, 1.0, 0.0, 0.65, 0.0};
  {
    std::vector<PVAWaypoint> free_wps(3);
    free_wps[0].loc = {10, 1, 0, "fwp0"};
    free_wps[0].joint_pos = {0.6, 0.15, 1.35, 0.4, 0.35, -0.5};
    free_wps[0].velocity = std::array<double, 6>{0.4, -0.2, 0.25, 0.2, -0.15, -0.3};
    // acceleration intentionally left free!

    free_wps[1].loc = {15, 1, 1, "fwp1"};
    free_wps[1].joint_pos = {-0.4, 0.0, 1.65, -0.5, 0.60, 0.6};
    // velocity intentionally left free; acceleration pinned!
    free_wps[1].acceleration = std::array<double, 6>{-0.2, 0.1, -0.1, 0.2, -0.1, 0.1};

    free_wps[2].loc = {20, 1, 2, "fwp2"};
    free_wps[2].joint_pos = start_q;
    free_wps[2].velocity = std::array<double, 6>{0, 0, 0, 0, 0, 0};
    free_wps[2].acceleration = std::array<double, 6>{0, 0, 0, 0, 0, 0};

    JointPVASolver::MultiWaypointResult free_res;
    SourceLocation err_loc;
    std::string err_code, err_msg;
    ASSERT_TRUE(JointPVASolver::solve_multi_waypoint(
      start_q, free_wps, limits, 0.85, 0.85, 0.9, free_res, err_loc, err_code, err_msg))
      << err_code << ": " << err_msg;
    ASSERT_EQ(free_res.segment_durations.size(), 3u);
    double sum_dur = 0.0;
    for (double d : free_res.segment_durations) {
      EXPECT_GT(d, 0.0);
      sum_dur += d;
    }
    EXPECT_NEAR(free_res.trajectory.duration_sec, sum_dur, 1e-6);
    audit_pva_traj(free_res.trajectory, 0.85, 0.85, 0.9);

    // Check ACTUAL sampled trajectory at waypoint timestamps (not just optimized_v/a!).
    const size_t idx0 = static_cast<size_t>(std::llround(free_res.segment_durations[0] * 1000.0));
    const size_t idx1 = static_cast<size_t>(std::llround(
      (free_res.segment_durations[0] + free_res.segment_durations[1]) * 1000.0));
    ASSERT_LT(idx0, free_res.trajectory.samples.size());
    ASSERT_LT(idx1, free_res.trajectory.samples.size());
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_NEAR(free_res.trajectory.samples[idx0].q[j], free_wps[0].joint_pos[j], 1e-4);
      EXPECT_NEAR(free_res.trajectory.samples[idx0].dq[j], (*free_wps[0].velocity)[j], 1e-4);
      EXPECT_NEAR(free_res.trajectory.samples[idx1].q[j], free_wps[1].joint_pos[j], 1e-4);
      EXPECT_NEAR(free_res.trajectory.samples[idx1].ddq[j], (*free_wps[1].acceleration)[j], 1e-3);
      // Rest start & end.
      EXPECT_NEAR(free_res.trajectory.samples.front().dq[j], 0.0, 1e-7);
      EXPECT_NEAR(free_res.trajectory.samples.front().ddq[j], 0.0, 1e-6);
      EXPECT_NEAR(free_res.trajectory.samples.back().dq[j], 0.0, 1e-7);
      EXPECT_NEAR(free_res.trajectory.samples.back().ddq[j], 0.0, 1e-6);
    }
  }

  // C) Full multi-waypoint with pinned (P,V,A) + free + explicit dt + negative/cancellation checks.
  std::vector<PVAWaypoint> wps(4);
  wps[0].loc = {10, 1, 0, "wp0"};
  wps[0].joint_pos = {0.8, 0.1, 1.4, 0.6, 0.2, -0.8};
  wps[0].velocity = std::array<double, 6>{0.5, -0.3, 0.4, 0.3, -0.2, -0.4};
  wps[0].acceleration = std::array<double, 6>{0.2, 0.1, -0.2, 0.4, -0.3, 0.1};
  wps[1].loc = {15, 1, 1, "wp1"};
  wps[1].joint_pos = {-0.6, -0.2, 1.8, -0.9, 0.7, 0.9};
  wps[2].loc = {20, 1, 2, "wp2"};
  wps[2].joint_pos = {0.3, 0.4, 1.2, 0.4, 0.3, 0.2};
  wps[2].dt = 1.2;
  wps[3].loc = {25, 1, 3, "wp3"};
  wps[3].joint_pos = start_q;
  wps[3].velocity = std::array<double, 6>{0, 0, 0, 0, 0, 0};
  wps[3].acceleration = std::array<double, 6>{0, 0, 0, 0, 0, 0};

  JointPVASolver::MultiWaypointResult res;
  SourceLocation err_loc;
  std::string err_code, err_msg;
  ASSERT_TRUE(JointPVASolver::solve_multi_waypoint(
    start_q, wps, limits, 0.85, 0.85, 0.9, res, err_loc, err_code, err_msg))
    << err_code << ": " << err_msg;
  ASSERT_EQ(res.segment_durations.size(), 4u);
  EXPECT_NEAR(res.segment_durations[2], 1.2, 1e-3);
  audit_pva_traj(res.trajectory, 0.85, 0.85, 0.9);

  // Verify actual trajectory sample at waypoint 0 matches pinned (P, V, A).
  const size_t idx_wp0 = static_cast<size_t>(std::llround(res.segment_durations[0] * 1000.0));
  ASSERT_LT(idx_wp0, res.trajectory.samples.size());
  for (size_t j = 0; j < 6; ++j) {
    EXPECT_NEAR(res.trajectory.samples[idx_wp0].q[j], wps[0].joint_pos[j], 1e-4);
    EXPECT_NEAR(res.trajectory.samples[idx_wp0].dq[j], (*wps[0].velocity)[j], 1e-4);
    EXPECT_NEAR(res.trajectory.samples[idx_wp0].ddq[j], (*wps[0].acceleration)[j], 1e-3);
  }

  // Error diagnostics: empty waypoints, invalid scale, out-of-limits waypoint.
  {
    JointPVASolver::MultiWaypointResult bad;
    EXPECT_FALSE(JointPVASolver::solve_multi_waypoint(
      start_q, {}, limits, 0.85, 0.85, 0.9, bad, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_EMPTY_PVA");

    EXPECT_FALSE(JointPVASolver::solve_multi_waypoint(
      start_q, wps, limits, 0.0, 0.85, 0.9, bad, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_INVALID_LIMITS");

    auto oob_wps = wps;
    oob_wps[0].joint_pos[1] = 10.0;
    EXPECT_FALSE(JointPVASolver::solve_multi_waypoint(
      start_q, oob_wps, limits, 0.85, 0.85, 0.9, bad, err_loc, err_code, err_msg));
    EXPECT_EQ(err_code, "ERR_JOINT_POS_LIMIT");
  }

  // Immediate & mid-optimization cooperative cancellation both return ERR_CANCELLED.
  {
    JointPVASolver::MultiWaypointResult cancelled_res;
    EXPECT_FALSE(JointPVASolver::solve_multi_waypoint(
      start_q, wps, limits, 0.85, 0.85, 0.9, cancelled_res, err_loc, err_code, err_msg,
      []() { return true; }));
    EXPECT_EQ(err_code, "ERR_CANCELLED");

    int checks = 0;
    EXPECT_FALSE(JointPVASolver::solve_multi_waypoint(
      start_q, wps, limits, 0.85, 0.85, 0.9, cancelled_res, err_loc, err_code, err_msg,
      [&checks]() { return ++checks >= 3; }));
    EXPECT_EQ(err_code, "ERR_CANCELLED");
  }
}

}  // namespace

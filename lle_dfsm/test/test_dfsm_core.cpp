// Checks the C++ control law against the Python implementation and the paper's worked example.
#include <gtest/gtest.h>

#include <cmath>

#include "lle_dfsm/dfsm_core.hpp"

using namespace lle_dfsm;

TEST(Mamdani, MatchesPythonAndWorkedExample)
{
  // u, v, kappa (Table 3), rho (Table 4) from lle_dfsm.fuzzy.infer
  const double cases[][4] = {
    {0.456, 0.024, 0.487282562278, 0.313429181495},
    {-0.238, 0.027, 0.359208751793, 0.484630858707},
    {-1, -0.058, 0.751652033830, 0.084227088402},
    {0.3, -0.7, 0.469512195122, 0.604838709677},
    {0.9, 0.1, 0.694644067797, 0.163647058824},
    {0.0, 0.0, 0.083200000000, 0.916800000000}};
  for (const auto & c : cases) {
    EXPECT_NEAR(mamdani(c[0], c[1], gain_rules()), c[2], 1e-10);
    EXPECT_NEAR(mamdani(c[0], c[1], layer_rules()), c[3], 1e-10);
  }
  // Paper Figures 2 and 3 at 10.25 s: hip kappa 0.4872, knee kappa 0.3591, rho 0.0842.
  EXPECT_NEAR(mamdani(0.456, 0.024, gain_rules()), 0.4872, 5e-4);
  EXPECT_NEAR(mamdani(-0.238, 0.027, gain_rules()), 0.3591, 5e-4);
  EXPECT_NEAR(mamdani(-1.0, -0.058, layer_rules()), 0.0842, 5e-4);
}

TEST(DualScheduler, MatchesPython)
{
  DualScheduler d({4.625, 8.0, 200.0, 425.0}, NAN, NAN);
  const double expected[][2] = {{4.905800000000, 256.250000000000},
    {7.317381199130, 297.248475609756}, {7.684778494044, 341.575531479967},
    {7.658371705341, 341.672370547907}, {7.327812637282, 299.255135422005}};
  for (int n = 0; n < 5; ++n) {
    const double s = 300 * std::sin(0.7 * n) + 50 * n, e = -0.01 + 0.004 * n;
    const auto kp = d(s, e);
    EXPECT_NEAR(kp[0], expected[n][0], 1e-9);
    EXPECT_NEAR(kp[1], expected[n][1], 1e-9);
  }
  DualScheduler fixed({4.625, 8.0, 200.0, 425.0}, 8.0, 200.0);
  const auto kp = fixed(1000.0, 0.5);
  EXPECT_EQ(kp[0], 8.0);
  EXPECT_EQ(kp[1], 200.0);
}

TEST(SlidingMode, MatchesPython)
{
  const JointModel hip{26.459, 0.002, 0.237, 1.607, 4.661};
  const auto out = sliding_mode(hip, {10., 20., -30., 40.}, {9.9, 21., -25.}, 6.0, 300.0);
  EXPECT_NEAR(out.s, 7.5, 1e-9);
  EXPECT_NEAR(out.h, 36147.95, 1e-6);
  EXPECT_NEAR(out.u, 2.882374617332472, 1e-12);
}

TEST(Reference, DerivativesAreConsistent)
{
  const std::vector<double> c{21.512, 19.001, -3.136, -2.851, -1.094, -0.608, 1.993, -0.468, -0.123};
  const double h = 1e-5;
  for (double t : {0.0, 0.37, 1.9}) {
    const auto r = fourier(c, 2.5, t), rp = fourier(c, 2.5, t + h), rm = fourier(c, 2.5, t - h);
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR((rp[k] - rm[k]) / (2 * h), r[k + 1], 1e-4 * (1 + std::abs(r[k + 1])));
    }
  }
  // The startup blend starts at the held angle with zero derivatives and ends on the reference.
  const auto r0 = fourier(c, 2.5, 0.0);
  const auto b0 = blend(3.0, r0, 0.0, 3.0);
  EXPECT_DOUBLE_EQ(b0[0], 3.0);
  EXPECT_NEAR(b0[1], 0.0, 1e-12);
  EXPECT_NEAR(b0[2], 0.0, 1e-12);
  const auto r3 = fourier(c, 2.5, 3.0);
  const auto b3 = blend(3.0, r3, 3.0, 3.0);
  for (int k = 0; k < 4; ++k) {EXPECT_DOUBLE_EQ(b3[k], r3[k]);}
}

TEST(Load, PaperSchedules)
{
  const auto train = LoadSchedule::preset(1);
  EXPECT_DOUBLE_EQ(train(7.0, 0.0), 0.8);
  EXPECT_DOUBLE_EQ(train(9.0, 30.0), -0.010 * 10.0);
  EXPECT_NEAR(train(12.05, 0.0), 0.3 * std::sin(2 * kPi * 5 * 12.05), 1e-12);
  EXPECT_DOUBLE_EQ(LoadSchedule::preset(0)(7.0, 100.0), 0.0);
}

TEST(CurrentDrive, StepResponseAndModel)
{
  CurrentDrive d(0.5, 100.0, 0.001);
  double tau = 0.0;
  for (int n = 0; n < 10; ++n) {tau = d.step(2.0);}
  EXPECT_NEAR(tau, 1.0 * (1 - std::exp(-1.0)), 1e-12);  // 10 ms = one time constant
  const auto m = drive_model(0.5, 100.0, 0.1171, 0.05, 1.7861);
  EXPECT_NEAR(m.b, 28.6479, 1e-3);
  EXPECT_NEAR(m.a3, 0.001171, 1e-9);
  EXPECT_NEAR(m.a1, 0.067861, 1e-9);
}

TEST(Metrics, Rmse)
{
  TrialMetrics m;
  m.add(1.0, 0.0, 0.0, 12.0, 0.5);
  m.add(-1.0, 2.0, 13.0, 12.0, 1.5);
  EXPECT_DOUBLE_EQ(m.rmse(), 1.0);
  EXPECT_DOUBLE_EQ(m.tv_per_s(0.001), 2.0 / 0.002);
  EXPECT_DOUBLE_EQ(m.sat_pct(), 50.0);
  EXPECT_DOUBLE_EQ(m.outer_pct(), 50.0);
}
